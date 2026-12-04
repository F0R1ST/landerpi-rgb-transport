"""Heartbeat-bound control handoff. Default inspect never signals."""
import argparse
import ast
import errno
import json
import os
from pathlib import Path
import signal
import time

from .control_ownership import (TOPICS, EXECUTABLES, graph_conflicts, node_conflicts,
                                select_targets, valid_identity, same_identity)
from .run_heartbeat import read_heartbeat


SIGKILL = getattr(signal, 'SIGKILL', 9)  # Linux protocol value also works in offline Windows fakes.


LAUNCH_FILES = (
    '/home/ubuntu/ros2_ws/src/bringup/launch/bringup.launch.py',
    '/home/ubuntu/ros2_ws/src/app/launch/start_app.launch.py',
    '/home/ubuntu/ros2_ws/src/app/launch/lidar_node.launch.py',
    '/home/ubuntu/ros2_ws/src/app/launch/line_following_node.launch.py',
    '/home/ubuntu/ros2_ws/src/app/launch/object_tracking_node.launch.py',
    '/home/ubuntu/ros2_ws/src/app/launch/ar_app_node.launch.py',
    '/home/ubuntu/ros2_ws/src/app/launch/hand_gesture_node.launch.py',
    '/home/ubuntu/ros2_ws/src/peripherals/launch/joystick_control.launch.py',
    '/home/ubuntu/ros2_ws/src/driver/controller/launch/init_pose.launch.py',
)


class ProcFS:
    """Linux process adapter. Only send() can signal, always through stop_target()."""
    def __init__(self, root='/proc', uid=None):
        self.root = Path(root)
        self.uid = os.getuid() if uid is None else uid

    def read(self, pid):
        base = self.root / str(pid)
        try:
            # Read stat on both sides of cmdline/UID to reject an incoherent snapshot.
            before = (base / 'stat').read_text()
            argv = (base / 'cmdline').read_bytes().split(b'\0')
            argv = [a.decode('utf-8', errors='strict') for a in argv if a]
            uid_line = next(line for line in (base / 'status').read_text().splitlines()
                            if line.startswith('Uid:'))
            uids = [int(value) for value in uid_line.split()[1:]]
            after = (base / 'stat').read_text()
            # comm in parentheses may contain spaces or ')'; final ')' delimits it.
            first = before[before.rfind(')') + 2:].split()
            second = after[after.rfind(')') + 2:].split()
            if first[19] != second[19] or len(uids) != 4 or len(set(uids)) != 1:
                raise RuntimeError('inconsistent_process_identity:' + str(pid))
            return dict(pid=int(pid), argv=argv, start_ticks=second[19], uid=uids[0],
                        state=second[0])
        except (FileNotFoundError, ProcessLookupError):
            return None
        except (OSError, ValueError, UnicodeError, IndexError, StopIteration) as error:
            raise RuntimeError('process_identity_unreadable:' + str(pid)) from error

    def inventory(self):
        found = []
        for path in self.root.iterdir():
            if not path.name.isdigit() or int(path.name) <= 1:
                continue
            try:
                # Do not read other users' process argv.
                if path.stat().st_uid != self.uid:
                    continue
                process = self.read(int(path.name))
            except FileNotFoundError:
                continue
            if process and process['uid'] == self.uid:
                argv = process['argv']
                if any(a.startswith('/home/ubuntu/ros2_ws/') for a in argv):
                    found.append(process)
        return found

    def open_pidfd(self, pid):
        if not hasattr(os, 'pidfd_open'):
            return None
        try:
            return os.pidfd_open(pid, 0)
        except OSError as error:
            if error.errno in (errno.ENOSYS, errno.EINVAL):
                return None
            raise

    def close_pidfd(self, fd):
        if fd is not None:
            os.close(fd)

    def send(self, pid, sig, fd):
        if fd is not None:
            if not hasattr(signal, 'pidfd_send_signal'):
                raise RuntimeError('pidfd_signal_unavailable')
            signal.pidfd_send_signal(fd, sig, None, 0)
        else:
            os.kill(pid, sig)

    def alive(self, pid):
        current = self.read(pid)
        return current is not None and current.get('state') not in ('Z', 'X')


def exited(process):
    return process is None or process.get('state') in ('Z', 'X')


def _checked_signal(target, proc, lease_check, sig):
    # Open the kernel identity first, then re-read all recorded identity fields.
    try:
        fd = proc.open_pidfd(target['pid'])
    except ProcessLookupError:
        return False
    try:
        current = proc.read(target['pid'])
        if exited(current):return False
        if not same_identity(target, current):
            raise RuntimeError('process_identity_changed:' + str(target['pid']))
        lease_check()
        # Heartbeat reads may take time; distinguish normal exit from PID reuse.
        current = proc.read(target['pid'])
        if exited(current):return False
        if not same_identity(target, current):
            raise RuntimeError('process_identity_changed:' + str(target['pid']))
        try:proc.send(target['pid'], sig, fd)
        except ProcessLookupError:return False
        return True
    finally:
        proc.close_pidfd(fd)


def stop_target(target, proc, lease_check, timeout=1.5, clock=time.monotonic, sleep=time.sleep):
    """SIGTERM, bounded wait, then SIGKILL only for the same exact identity."""
    uid = getattr(proc, 'uid', target.get('uid'))
    if not valid_identity(target, uid):
        raise RuntimeError('invalid_handoff_target')
    current = proc.read(target['pid'])
    if exited(current):return 'terminated'
    if not same_identity(target, current):
        raise RuntimeError('process_identity_changed:' + str(target['pid']))
    if not _checked_signal(target, proc, lease_check, signal.SIGTERM):return 'terminated'
    deadline = clock() + max(0., min(float(timeout), 5.))
    while clock() < deadline:
        current = proc.read(target['pid'])
        if current is None or current.get('state') in ('Z', 'X'):
            return 'terminated'
        # This loop only waits. During normal exit cmdline can already be
        # empty before stat reports Z; revalidate identity before any SIGKILL.
        sleep(min(.05, max(0., deadline - clock())))
    if not proc.alive(target['pid']):
        return 'terminated'
    if not _checked_signal(target, proc, lease_check, SIGKILL):return 'terminated'
    return 'kill_sent'


def launch_source_check(paths=LAUNCH_FILES):
    """Read actual factory files; never execute launch source or use cached evidence."""
    records, conflicts = {}, []
    for filename in paths:
        try:
            source = Path(filename).read_text(encoding='utf-8')
            tree = ast.parse(source)
            respawns = [kw.value for node in ast.walk(tree) if isinstance(node, ast.Call)
                        for kw in node.keywords if kw.arg == 'respawn']
            unsafe = any(not (isinstance(value, ast.Constant) and value.value is False)
                         for value in respawns)
            records[filename] = dict(readable=True, respawn_enabled_or_dynamic=unsafe,
                                      source=source)
            if unsafe:
                conflicts.append('launch_respawn_or_dynamic:' + filename)
        except FileNotFoundError:
            records[filename] = dict(readable=False, reason='not_found')
        except (OSError, UnicodeError, SyntaxError) as error:
            records[filename] = dict(readable=False, reason=type(error).__name__)
            conflicts.append('launch_source_unreadable:' + filename)
    return records, conflicts


def snapshot(node):
    graph = {}
    for topic in TOPICS:
        graph[topic] = [dict(name=e.node_name, namespace=e.node_namespace, type=e.topic_type)
                        for e in node.get_publishers_info_by_topic(topic)]
    nodes = node.get_node_names_and_namespaces()
    return graph, nodes


def inspect_state(graph, nodes, processes, uid, launch_sources=None, launch_conflicts=()):
    targets, process_errors = select_targets(graph, processes, uid)
    conflicts = (graph_conflicts(graph, 'inspect') + node_conflicts(nodes)
                 + process_errors + list(launch_conflicts))
    return dict(ready=not conflicts, phase='inspect', conflicts=conflicts, targets=targets,
                graph=graph, processes=processes, nodes=nodes,
                launch_sources={} if launch_sources is None else launch_sources,
                actuator_commands_sent=False)


def _spin_for(rclpy, node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=min(.1, max(0., deadline - time.monotonic())))

def wait_handoff(ros,node,proc,lease_check,timeout=25.):
    """Allow ROS discovery to remove writers after the app processes have exited."""
    deadline=time.monotonic()+timeout
    while True:
        lease_check()
        graph,nodes=snapshot(node);remaining=proc.inventory()
        leftovers,errors=select_targets(graph,remaining,proc.uid)
        conflicts=graph_conflicts(graph,'trial')+node_conflicts(nodes)+errors
        conflicts+=['app_process_remains:'+p['node'] for p in leftovers]
        result=dict(ready=not conflicts,conflicts=conflicts,graph=graph,nodes=nodes,processes=remaining)
        if not conflicts or time.monotonic()>=deadline:return result
        _spin_for(ros,node,min(.2,max(0.,deadline-time.monotonic())))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--inspect', action='store_true')
    modes.add_argument('--apply', action='store_true')
    parser.add_argument('--heartbeat')
    parser.add_argument('--run-id')
    args = parser.parse_args(argv)
    if args.apply and not args.heartbeat:
        print(json.dumps(dict(ready=False, conflicts=['apply_requires_heartbeat'], targets=[], graph={}, processes=[])))
        return 2
    report = dict(ready=False, conflicts=[], targets=[], graph={}, processes=[],
                  phase='apply' if args.apply else 'inspect', actuator_commands_sent=False)
    node = None
    ros = None
    try:
        if args.apply:
            run = read_heartbeat(args.heartbeat,time.time(),args.run_id)
        import rclpy
        from rclpy.node import Node
        ros = rclpy
        rclpy.init()
        node = Node('control_handoff_inspector')
        _spin_for(rclpy, node, 3.)
        proc = ProcFS()
        graph, nodes = snapshot(node)
        report = inspect_state(graph, nodes, proc.inventory(), proc.uid)
        if args.apply and report['ready']:
            report['phase'] = 'apply'
            def lease_check():
                return read_heartbeat(args.heartbeat,time.time(),run['run_id'])
            # Preflight ALL identities before sending the first signal.
            lease_check()
            for target in report['targets']:
                current = proc.read(target['pid'])
                if not exited(current) and not same_identity(target, current):
                    raise RuntimeError('preflight_process_identity_changed:' + str(target['pid']))
            report['stopped'] = []
            for target in report['targets']:
                result = stop_target(target, proc, lease_check)
                report['stopped'].append(dict(pid=target['pid'], node=target['node'], result=result))
            report.update(wait_handoff(rclpy,node,proc,lease_check))
    except Exception as error:
        report['ready'] = False
        report.setdefault('conflicts', []).append(type(error).__name__ + ':' + str(error))
    finally:
        if node is not None:
            node.destroy_node()
        if ros is not None and ros.ok():
            ros.shutdown()
    print(json.dumps(report, allow_nan=False))
    return 0 if report['ready'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
