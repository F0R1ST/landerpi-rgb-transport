"""Fail-closed ownership policy; stdlib only, no ROS or process side effects."""
import json
import math
import os
from pathlib import Path
import re
import tempfile
from collections import Counter


TOPICS = (
    '/cmd_vel', '/controller/cmd_vel', '/servo_controller', '/joint_controller',
    '/ros_robot_controller/bus_servo/set_position', '/ros_robot_controller/set_motor',
)
EXECUTABLES = {
    'lidar_app': '/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller',
    'line_following': '/home/ubuntu/ros2_ws/install/app/lib/app/line_following',
    'object_tracking': '/home/ubuntu/ros2_ws/install/app/lib/app/object_tracking',
    'ar_app': '/home/ubuntu/ros2_ws/install/app/lib/app/ar_app',
    'hand_gesture': '/home/ubuntu/ros2_ws/install/app/lib/app/hand_gesture',
    'joystick_control': '/home/ubuntu/ros2_ws/install/peripherals/lib/peripherals/joystick_control',
    'init_pose': '/home/ubuntu/ros2_ws/install/controller/lib/controller/init_pose',
    'hand_trajectory': '/home/ubuntu/ros2_ws/install/app/lib/app/hand_trajectory',
}
TYPES = dict(zip(TOPICS, (
    'geometry_msgs/msg/Twist', 'geometry_msgs/msg/Twist',
    'servo_controller_msgs/msg/ServosPosition', 'sensor_msgs/msg/JointState',
    'ros_robot_controller_msgs/msg/ServosPosition', 'ros_robot_controller_msgs/msg/MotorsState',
)))
_FACTORY = {
    '/cmd_vel': set(),
    '/controller/cmd_vel': {'lidar_app', 'line_following', 'object_tracking', 'hand_gesture', 'joystick_control'},
    '/servo_controller': {'lidar_app', 'line_following', 'object_tracking', 'ar_app', 'hand_gesture', 'init_pose'},
    '/joint_controller': {'init_pose'},
    '/ros_robot_controller/bus_servo/set_position': {'servo_manager'},
    '/ros_robot_controller/set_motor': {'odom_publisher', 'hand_gesture'},
}
_TRIAL = {
    '/cmd_vel': set(),
    '/controller/cmd_vel': {'corridor_velocity_guard', 'corridor_full_flow_runner'},
    '/servo_controller': {'visual_green_pick_trial'}, '/joint_controller': set(),
    '/ros_robot_controller/bus_servo/set_position': {'servo_manager'},
    '/ros_robot_controller/set_motor': {'odom_publisher'},
}
_FORWARDERS = {
    '/ros_robot_controller/bus_servo/set_position': 'servo_manager',
    '/ros_robot_controller/set_motor': 'odom_publisher',
}
WATCHED_NODES = frozenset(EXECUTABLES) | {
    'servo_manager', 'odom_publisher', 'corridor_mission', 'corridor_velocity_guard',
    'corridor_full_flow_runner', 'visual_green_pick_trial', 'control_ownership_watch',
}


def graph_conflicts(graph, phase='trial'):
    """Validate publisher endpoints, including duplicates and mandatory forwarders."""
    if phase not in ('inspect', 'trial'):
        return ['invalid_ownership_phase']
    if not isinstance(graph, dict):
        return ['invalid_graph']
    allowed = _FACTORY if phase == 'inspect' else _TRIAL
    conflicts = []
    for topic in TOPICS:
        entries = graph.get(topic)
        if not isinstance(entries, list):
            conflicts.append('missing_or_invalid_topic:' + topic)
            continue
        counts = Counter()
        for entry in entries:
            if not isinstance(entry, dict):
                conflicts.append('invalid_endpoint:' + topic)
                continue
            name, namespace = entry.get('name'), entry.get('namespace')
            if not isinstance(name, str) or not isinstance(namespace, str):
                conflicts.append('invalid_endpoint:' + topic)
                continue
            counts[(name, namespace)] += 1
            if namespace != '/' or name not in allowed[topic]:
                conflicts.append('unexpected_publisher:' + topic + ':' + namespace + ':' + name)
            if entry.get('type') != TYPES[topic]:
                conflicts.append('unexpected_type:' + topic + ':' + name)
        for (name, namespace), count in counts.items():
            if count > 1:
                conflicts.append('duplicate_publisher:' + topic + ':' + namespace + ':' + name)
        if topic in _FORWARDERS and counts[(_FORWARDERS[topic], '/')] != 1:
            conflicts.append('forwarder_count:' + topic)
    return conflicts


def node_conflicts(nodes):
    """Detect duplicate guarded identities even when they have no publisher yet."""
    conflicts = []
    counts = Counter()
    if not isinstance(nodes, (list, tuple)):
        return ['invalid_nodes']
    for entry in nodes:
        if not isinstance(entry, (list, tuple)) or len(entry) != 2:
            conflicts.append('invalid_node_identity')
            continue
        name, namespace = entry
        if not isinstance(name, str) or not isinstance(namespace, str):
            conflicts.append('invalid_node_identity')
            continue
        if name in WATCHED_NODES:
            counts[(name, namespace)] += 1
            if namespace != '/':
                conflicts.append('unexpected_node_namespace:' + name + ':' + namespace)
    for (name, namespace), count in counts.items():
        if count > 1:
            conflicts.append('duplicate_node:' + namespace + ':' + name)
    return conflicts


def process_node(process):
    """Exact installed argv[1] only; no basename matching of app executables."""
    if not isinstance(process, dict):
        return None
    argv = process.get('argv')
    if not isinstance(argv, list) or len(argv) < 2 or not all(isinstance(a, str) for a in argv):
        return None
    if not re.fullmatch(r'/usr/bin/python3(?:\.\d+)?', argv[0]):
        return None
    return next((name for name, path in EXECUTABLES.items() if argv[1] == path), None)


def valid_identity(process, uid):
    return (process_node(process) is not None and type(process.get('pid')) is int
            and process['pid'] > 1 and type(process.get('uid')) is int
            and process['uid'] == uid and isinstance(process.get('start_ticks'), str)
            and process['start_ticks'].isdigit() and int(process['start_ticks']) > 0)


def same_identity(expected, current):
    return (isinstance(current, dict) and all(current.get(key) == expected.get(key)
                                             for key in ('pid', 'argv', 'start_ticks', 'uid')))


def select_targets(graph, processes, uid):
    """Return exact own-user app identities; driver/sensor processes stay untouched."""
    conflicts = []
    targets = []
    counts = Counter()
    if not isinstance(processes, list):
        return [], ['invalid_process_inventory']
    for process in processes:
        name = process_node(process)
        argv = process.get('argv', []) if isinstance(process, dict) else []
        # An installed app with the wrong interpreter/identity is a mismatch, never a target.
        installed_app = isinstance(argv, list) and len(argv) > 1 and argv[1] in EXECUTABLES.values()
        if installed_app and not valid_identity(process, uid):
            conflicts.append('invalid_process_identity:' + str(process.get('pid')))
        elif name is not None:
            counts[name] += 1
            targets.append(dict(process, node=name))
    for name, count in counts.items():
        if count != 1:
            conflicts.append('duplicate_app_process:' + name)
    present = set()
    if isinstance(graph, dict):
        for entries in graph.values():
            if isinstance(entries, list):
                present.update(e.get('name') for e in entries if isinstance(e, dict)
                               and isinstance(e.get('name'), str) and e['name'] in EXECUTABLES)
    for name in sorted(present):
        if counts[name] != 1:
            conflicts.append('publisher_process_mismatch:' + name)
    pids = [p['pid'] for p in targets]
    if len(pids) != len(set(pids)):
        conflicts.append('duplicate_target_pid')
    return sorted(targets, key=lambda p: p['pid']), conflicts


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('duplicate_json_field')
        result[key] = value
    return result


def _invalid_constant(value):
    raise ValueError('nonfinite_json_number')


def read_ownership(path, trial_id, now):
    """Fresh atomic registry required at every actuation gate; denial raises."""
    if not isinstance(trial_id, str) or not trial_id:
        raise ValueError('invalid_ownership_trial_id')
    if isinstance(now, bool) or not isinstance(now, (int, float)) or not math.isfinite(now):
        raise ValueError('invalid_ownership_now')
    try:
        data = json.loads(Path(path).read_text(encoding='utf-8'), object_pairs_hook=_unique_object,
                          parse_constant=_invalid_constant)
    except (OSError, TypeError, UnicodeError, RecursionError) as error:
        raise RuntimeError('ownership_unreadable') from error
    if (not isinstance(data, dict) or data.get('allowed') is not True
            or data.get('trial_id') != trial_id or data.get('conflicts') != []):
        raise RuntimeError('ownership_denied')
    stamp = data.get('stamp')
    if (isinstance(stamp, bool) or not isinstance(stamp, (int, float))
            or not math.isfinite(stamp) or not 0 <= now - stamp <= .8):
        raise RuntimeError('ownership_not_current')
    return data


def atomic_write_json(path, data):
    """Publish a complete record using a same-directory atomic replacement."""
    path = Path(path)
    payload = json.dumps(data, allow_nan=False, sort_keys=True) + '\n'
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                         prefix='.' + path.name + '.', delete=False) as stream:
            temporary = stream.name
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None:
            try:
                os.unlink(temporary)
            except FileNotFoundError:
                pass
