"""Run the guard's real callbacks/tick; replace only unavailable ROS and time."""
import importlib.util
import json
import os
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch

from corridor.settings import Settings


ROOT = Path(__file__).resolve().parents[1]


class Twist:
    def __init__(self, linear=0.0, angular=0.0):
        self.linear = NS(x=linear, y=0.0, z=0.0)
        self.angular = NS(x=0.0, y=0.0, z=angular)


class Subscription:
    def __init__(self, msg_type):
        self.handle = self
        self.msg_type, self.raw, self.packets = msg_type, False, []

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def take_message(self, msg_type, raw):
        return self.packets.pop(0) if self.packets else None


class RosNode:
    def __init__(self, name):
        self.name, self.subscriptions, self.outputs = name, {}, {}
        self.graph = {}
        self.nodes = [('corridor_velocity_guard', '/'), ('corridor_mission', '/')]

    def create_subscription(self, msg_type, topic, callback, qos, **kwargs):
        sub = Subscription(msg_type)
        self.subscriptions[topic] = sub
        return sub

    def create_publisher(self, msg_type, topic, qos):
        self.outputs[topic] = []
        return NS(publish=self.outputs[topic].append)

    def create_timer(self, *args):
        return None

    def get_name(self):
        return self.name

    def get_namespace(self):
        return '/'

    def get_node_names(self):
        return [name for name, namespace in self.nodes]

    def get_node_names_and_namespaces(self):
        return self.nodes

    def get_publishers_info_by_topic(self, topic):
        return self.graph.get(topic, [])

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=1_000_000_000_000))


def load_guard(settings):
    def module(name, **values):
        result = ModuleType(name)
        result.__dict__.update(values)
        return result

    bindings = {
        'geometry_msgs.msg': module('geometry_msgs.msg', Twist=Twist, PolygonStamped=object),
        'nav_msgs.msg': module('nav_msgs.msg', Odometry=object),
        'sensor_msgs.msg': module('sensor_msgs.msg', LaserScan=object),
        'std_msgs.msg': module('std_msgs.msg', String=object),
        'rclpy': module('rclpy'),
        'rclpy.node': module('rclpy.node', Node=RosNode),
        'rclpy.callback_groups': module('rclpy.callback_groups', CallbackGroup=object),
        'rclpy.qos': module('rclpy.qos', qos_profile_sensor_data=object()),
        'rclpy.time': module('rclpy.time', Time=object),
        'tf2_ros': module('tf2_ros', Buffer=lambda: object(), TransformListener=lambda *args: object()),
        'corridor.ros_common': module('corridor.ros_common', configure=lambda node: (settings, True),
                                    seconds=lambda stamp: stamp, yaw=lambda rotation: 0.,
                                    json_message=lambda data: data, run=lambda cls: None),
    }
    spec = importlib.util.spec_from_file_location('corridor._streamlined_guard_test', ROOT / 'corridor/velocity_guard.py')
    result = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, bindings):
        spec.loader.exec_module(result)
    return result


class VelocityGuardStreamlinedTests(unittest.TestCase):
    def setUp(self):
        self.settings = Settings(collision_monitor_enabled=True, robot_length=.4, robot_width=.3)
        self.module = load_guard(self.settings)
        self.now = 100.
        self.sequence = 0
        self.run_calls = []
        spec = importlib.util.spec_from_file_location('_streamlined_control_policy', ROOT.parents[1] / 'robot/control_ownership.py')
        self.control = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.control)
        self.run_access = ModuleType('corridor.run_access')
        self.run_access.current_run = self.current_run
        self.run_access.modules = lambda: (None, self.control)
        for patcher in (
            patch.dict(sys.modules, {'corridor.run_access': self.run_access}),
            patch.dict(os.environ, {'LANDERPI_HEARTBEAT_FILE': 'isolated-test-only',
                                    'LANDERPI_RUN_ID': 'test-run'}),
            patch.object(self.module.time, 'monotonic', side_effect=lambda: self.now),
            patch.object(self.module.time, 'time_ns', side_effect=lambda: int((self.now + 900.) * 1e9)),
        ):
            patcher.start()
            self.addCleanup(patcher.stop)
        self.node = self.module.VelocityGuard()
        self.valid_graph()

    def current_run(self):
        self.run_calls.append(())
        return {'run_id': 'test-run'}

    def valid_graph(self):
        for topic, name in (('/controller/cmd_vel', 'corridor_velocity_guard'),
                            ('/ros_robot_controller/set_motor', 'odom_publisher'),
                            ('/ros_robot_controller/bus_servo/set_position', 'servo_manager')):
            self.node.graph[topic] = [NS(node_name=name, node_namespace='/', topic_type=self.control.TYPES[topic])]

    def packet(self, sub, message):
        self.sequence += 1
        stamp = int((self.now + 900.) * 1e9) - 10000 + self.sequence
        sub.packets.append((message, {'source_timestamp': stamp, 'received_timestamp': stamp + 1}))

    def inputs(self, raw=True, filtered=True, linear=.06, angular=.2, session='test'):
        self.packet(self.node.permit_sub, NS(data=json.dumps({'session_id': session, 'enabled': True})))
        if raw and self.node.raw_sub is not None:
            self.packet(self.node.raw_sub, Twist(linear, angular))
        if filtered:
            self.packet(self.node.command_sub, Twist(linear, angular))

    def tick(self):
        self.node.tick()
        msg = self.node.outputs[self.node.output_topic][-1]
        return msg.linear.x, msg.angular.z

    @property
    def status(self):
        return self.node.outputs['/corridor/guard_status'][-1]

    def test_native_filtered_command_passes_without_footprint_or_python_sensor_measurement(self):
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))
        self.assertTrue(self.status['ready'])
        self.assertIsNone(self.status['sensors_fresh'])
        self.assertIsNone(self.status['clear'])
        self.assertEqual(self.status['sensor_supervision'], 'native_collision_monitor')
        self.assertEqual(self.run_calls, [()])

    def unresolved_arm(self,kind=None):
        return NS(node_name='_NODE_NAME_UNKNOWN_',node_namespace='_NODE_NAMESPACE_UNKNOWN_',
                  topic_type=kind or self.control.TYPES['/servo_controller'])

    def test_unresolved_arm_discovery_keeps_stopped_work_lease(self):
        from corridor.arm_protocol import interlock
        from test_arm_protocol import context
        self.node.graph['/servo_controller']=[self.unresolved_arm()]
        self.packet(self.node.permit_sub,NS(data=json.dumps(dict(session_id='session',enabled=False))))
        self.assertEqual(self.tick(),(0.,0.))
        self.assertFalse(self.status['ready'])
        self.assertIsNone(self.status['fault'])
        self.assertEqual(self.status['conflicts'],[])
        status,_=context(stamp=1000.);status['input_issue']='velocity_guard_not_ready'
        self.assertEqual(interlock(status,self.status,1000.01,status['request']),'')

    def test_pending_arm_discovery_stops_driving_then_resolves_without_latched_fault(self):
        self.node.graph['/servo_controller']=[self.unresolved_arm()]
        self.inputs();self.assertEqual(self.tick(),(0.,0.))
        self.assertIsNone(self.status['fault'])
        self.assertEqual(self.status['blocked_reason'],'controller_discovery_pending')
        self.now+=.6
        self.node.graph['/servo_controller']=[NS(node_name='visual_green_pick_trial',node_namespace='/',
            topic_type=self.control.TYPES['/servo_controller'])]
        self.inputs();self.assertEqual(self.tick(),(.06,.2))
        self.assertTrue(self.status['ready']);self.assertIsNone(self.status['fault'])

    def test_resolved_foreign_arm_publisher_still_stops(self):
        self.node.graph['/servo_controller']=[self.unresolved_arm()]
        self.inputs();self.tick()
        self.now+=.6
        self.node.graph['/servo_controller']=[NS(node_name='foreign_arm',node_namespace='/',
            topic_type=self.control.TYPES['/servo_controller'])]
        self.inputs();self.assertEqual(self.tick(),(0.,0.))
        self.assertEqual(self.status['fault'],'competing_velocity_publisher')
        self.assertTrue(any('foreign_arm' in c for c in self.status['conflicts']))

    def test_unknown_arm_does_not_hide_known_foreign_publisher(self):
        self.node.graph['/servo_controller']=[self.unresolved_arm(),NS(node_name='foreign_arm',
            node_namespace='/',topic_type=self.control.TYPES['/servo_controller'])]
        self.inputs();self.assertEqual(self.tick(),(0.,0.))
        self.assertEqual(self.status['fault'],'competing_velocity_publisher')

    def test_wrong_type_and_unknown_velocity_publishers_keep_existing_conflict_handling(self):
        self.node.graph['/servo_controller']=[self.unresolved_arm('wrong/type')]
        self.inputs();self.assertEqual(self.tick(),(0.,0.))
        self.assertEqual(self.status['fault'],'competing_velocity_publisher')
        self.node.fault=None;self.now+=.6
        self.node.graph['/servo_controller']=[]
        self.node.graph['/cmd_vel']=[NS(node_name='_NODE_NAME_UNKNOWN_',
            node_namespace='_NODE_NAMESPACE_UNKNOWN_',topic_type='geometry_msgs/msg/Twist')]
        self.inputs();self.assertEqual(self.tick(),(0.,0.))
        self.assertEqual(self.status['fault'],'competing_velocity_publisher')

    def test_straight_mecanum_alignment_forwards_lateral_and_stops_all_axes(self):
        from dataclasses import replace
        self.node.cfg=replace(self.node.cfg,straight_visual=True)
        self.node.gate.cfg=self.node.cfg
        self.inputs(raw=False,filtered=False)
        for sub in (self.node.raw_sub,self.node.command_sub):
            message=Twist(.02,0.);message.linear.y=.02
            self.packet(sub,message)
        self.tick();message=self.node.outputs[self.node.output_topic][-1]
        self.assertEqual((message.linear.x,message.linear.y,message.angular.z),(.02,.02,0.))
        self.assertEqual(self.status['lateral'],.02)
        self.packet(self.node.permit_sub,NS(data=json.dumps({'session_id':'test','enabled':False})))
        self.tick();message=self.node.outputs[self.node.output_topic][-1]
        self.assertEqual((message.linear.x,message.linear.y,message.angular.z),(0.,0.,0.))

    def test_native_guard_subscribes_only_to_command_and_permit_inputs(self):
        self.assertEqual(set(self.node.subscriptions), {'/corridor/nav_cmd_vel',
                         '/corridor/collision_checked_cmd_vel', '/corridor/motion_permit'})

    def test_missing_raw_stops_then_fresh_raw_recovers(self):
        self.inputs(raw=False)
        self.assertEqual(self.tick(), (0., 0.))
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))

    def test_missing_filtered_stops_then_fresh_filtered_recovers(self):
        self.inputs(filtered=False)
        self.assertEqual(self.tick(), (0., 0.))
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))

    def test_fresh_monitor_output_does_not_mask_stale_upstream_intent(self):
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))
        self.now += .31
        self.inputs(raw=False)
        self.assertEqual(self.tick(), (0., 0.))
        self.assertFalse(self.status['raw_command_fresh'])
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))

    def test_fresh_upstream_intent_does_not_mask_stale_monitor_output(self):
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))
        self.now += .31
        self.inputs(filtered=False)
        self.assertEqual(self.tick(), (0., 0.))
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))

    def test_competing_base_controller_blocks(self):
        self.node.graph['/controller/cmd_vel'].append(NS(node_name='joystick_control', node_namespace='/',
                    topic_type='geometry_msgs/msg/Twist'))
        self.inputs()
        self.assertEqual(self.tick(), (0., 0.))
        self.assertTrue(self.status['conflicts'])

    def test_competing_arm_controller_blocks_navigation(self):
        self.node.graph['/servo_controller'] = [NS(node_name='other_arm_mover', node_namespace='/',
                    topic_type='servo_controller_msgs/msg/ServosPosition')]
        self.inputs()
        self.assertEqual(self.tick(), (0., 0.))
        self.assertTrue(any('/servo_controller' in value for value in self.status['conflicts']))

    def test_missing_arm_forwarder_blocks_navigation(self):
        del self.node.graph['/ros_robot_controller/bus_servo/set_position']
        self.inputs()
        self.assertEqual(self.tick(), (0., 0.))
        self.assertIn('forwarder_count:/ros_robot_controller/bus_servo/set_position', self.status['conflicts'])

    def test_duplicate_arm_node_blocks_even_without_publisher(self):
        self.node.nodes += [('visual_green_pick_trial', '/'), ('visual_green_pick_trial', '/')]
        self.inputs()
        self.assertEqual(self.tick(), (0., 0.))
        self.assertIn('duplicate_node:/:visual_green_pick_trial', self.status['conflicts'])

    def test_unusable_dds_packet_drops_without_latching_and_fresh_input_recovers(self):
        self.inputs()
        self.node.command_sub.packets[0] = (Twist(.06, .2), {'source_timestamp': 0})
        self.assertEqual(self.tick(), (0., 0.))
        self.assertIsNone(self.status['fault'])
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))

    def test_malformed_dds_metadata_never_raises_or_becomes_a_mission_fault(self):
        for metadata in (None, {}, {'source_timestamp': True}, {'source_timestamp': '123'}):
            with self.subTest(metadata=metadata):
                self.inputs()
                self.node.command_sub.packets[0] = (Twist(.06, .2), metadata)
                self.assertEqual(self.tick(), (0., 0.))
                self.assertIsNone(self.status['fault'])
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))

    def test_legacy_sensor_and_proximity_loss_zero_then_recover_without_fault(self):
        self.module.configure = lambda node: (Settings(), True)
        self.node = self.module.VelocityGuard()
        self.valid_graph()
        self.node.nearest = .5
        self.node.scan_at = self.node.odom_at = self.now
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))
        self.now += .81
        self.inputs()
        self.assertEqual(self.tick(), (0., 0.))
        self.assertIsNone(self.status['fault'])
        self.node.scan_at = self.node.odom_at = self.now
        self.node.nearest = 0.
        self.inputs()
        self.assertEqual(self.tick(), (0., 0.))
        self.assertIsNone(self.status['fault'])
        self.node.nearest = .5
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))

    def test_stop_heartbeat_loss_blocks(self):
        self.run_access.current_run = lambda: (_ for _ in ()).throw(RuntimeError('heartbeat_expired'))
        self.inputs()
        self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.status['fault'], 'stop_heartbeat_lost: heartbeat_expired')

    def test_output_clamps_and_y_axis_refusal_are_preserved(self):
        self.inputs(linear=1., angular=2.)
        self.assertEqual(self.tick(), (.08, .3))
        self.inputs()
        self.node.command_sub.packets[0][0].linear.y = .01
        self.assertEqual(self.tick(), (0., 0.))

    def test_subfloor_filtered_turn_stops_both_axes(self):
        self.node.cfg = Settings(collision_monitor_enabled=True, actuator_angular_floor=.15)
        self.inputs(angular=.1)
        self.assertEqual(self.tick(), (0., 0.))
        self.assertEqual(self.status['blocked_reason'], 'filtered_turn_below_effective_speed')

    def test_new_session_cannot_reuse_previous_command(self):
        self.inputs()
        self.assertEqual(self.tick(), (.06, .2))
        self.inputs(raw=False, filtered=False, session='next')
        self.assertEqual(self.tick(), (0., 0.))
        self.inputs(session='next')
        self.assertEqual(self.tick(), (.06, .2))

    def test_close_publishes_three_zero_commands(self):
        with patch.object(self.module.time, 'sleep'):
            self.node.close()
        outputs = self.node.outputs[self.node.output_topic]
        self.assertEqual([(msg.linear.x, msg.angular.z) for msg in outputs], [(0., 0.)] * 3)


if __name__ == '__main__':
    unittest.main()
