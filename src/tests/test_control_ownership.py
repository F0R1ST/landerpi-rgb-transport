"""Offline ownership policy and fake /proc tests; never use real signals or ROS."""
import copy
import json
import signal
import tempfile
import unittest
import contextlib
import io
import types
from unittest.mock import patch
from pathlib import Path


class OwnershipTests(unittest.TestCase):
    def policy(self):
        from robot import control_ownership
        return control_ownership

    def graph(self):
        return {
            '/cmd_vel': [], '/controller/cmd_vel': [], '/servo_controller': [],
            '/joint_controller': [],
            '/ros_robot_controller/bus_servo/set_position': [
                {'name': 'servo_manager', 'namespace': '/', 'type': 'ros_robot_controller_msgs/msg/ServosPosition'}],
            '/ros_robot_controller/set_motor': [
                {'name': 'odom_publisher', 'namespace': '/', 'type': 'ros_robot_controller_msgs/msg/MotorsState'}],
        }

    def test_policy_module_available(self):
        import importlib.util
        self.assertIsNotNone(importlib.util.find_spec('robot.control_ownership'))

    def test_active_control_accepts_only_expected_writers_and_single_forwarders(self):
        p = self.policy(); graph = self.graph()
        graph['/controller/cmd_vel'] = [dict(name=n, namespace='/', type='geometry_msgs/msg/Twist')
                                      for n in ('corridor_velocity_guard', 'corridor_full_flow_runner')]
        graph['/servo_controller'] = [dict(name='visual_green_pick_trial', namespace='/',
                                         type='servo_controller_msgs/msg/ServosPosition')]
        self.assertEqual(p.graph_conflicts(graph), [])
        graph['/controller/cmd_vel'].append(copy.deepcopy(graph['/controller/cmd_vel'][0]))
        self.assertTrue(p.graph_conflicts(graph))

    def test_missing_forwarder_topic_namespace_unknown_and_type_fail_closed(self):
        p = self.policy()
        for mutate in (
            lambda g: g.pop('/cmd_vel'),
            lambda g: g['/ros_robot_controller/set_motor'].clear(),
            lambda g: g['/ros_robot_controller/set_motor'][0].update(namespace='/other'),
            lambda g: g['/ros_robot_controller/set_motor'][0].update(name='other'),
            lambda g: g['/ros_robot_controller/set_motor'][0].update(type='wrong'),
            lambda g: g['/ros_robot_controller/set_motor'].append(copy.deepcopy(g['/ros_robot_controller/set_motor'][0])),
        ):
            with self.subTest(mutate=mutate):
                graph = self.graph(); mutate(graph)
                self.assertTrue(p.graph_conflicts(graph))

    def test_factory_inventory_is_inspect_only(self):
        p = self.policy()
        # Sampled factory publishers are embedded so deployed tests need no PC capture.
        graph = {
            '/cmd_vel': [],
            '/controller/cmd_vel': [
                {'name': 'lidar_app', 'namespace': '/', 'type': 'geometry_msgs/msg/Twist'}],
            '/servo_controller': [
                {'name': 'lidar_app', 'namespace': '/', 'type': 'servo_controller_msgs/msg/ServosPosition'}],
            '/joint_controller': [
                {'name': 'init_pose', 'namespace': '/', 'type': 'sensor_msgs/msg/JointState'}],
            '/ros_robot_controller/bus_servo/set_position': [
                {'name': 'servo_manager', 'namespace': '/', 'type': 'ros_robot_controller_msgs/msg/ServosPosition'}],
            '/ros_robot_controller/set_motor': [
                {'name': 'odom_publisher', 'namespace': '/', 'type': 'ros_robot_controller_msgs/msg/MotorsState'},
                {'name': 'hand_gesture', 'namespace': '/', 'type': 'ros_robot_controller_msgs/msg/MotorsState'}],
        }
        self.assertEqual(p.graph_conflicts(graph, 'inspect'), [])
        self.assertTrue(p.graph_conflicts(graph, 'trial'))

    def test_exact_process_mapping_uid_and_driver_never_targeted(self):
        p = self.policy(); graph = self.graph()
        graph['/controller/cmd_vel'] = [dict(name='lidar_app', namespace='/', type='geometry_msgs/msg/Twist')]
        app = dict(pid=22, uid=1000, argv=['/usr/bin/python3', '/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller'], start_ticks='42')
        driver = dict(pid=23, uid=1000, argv=['/usr/bin/python3', '/home/ubuntu/ros2_ws/install/controller/lib/controller/odom_publisher'], start_ticks='43')
        targets, conflicts = p.select_targets(graph, [app,driver], 1000)
        self.assertEqual([x['pid'] for x in targets], [22]); self.assertEqual(conflicts, [])
        for change in ({'uid':1001}, {'pid':1}, {'argv':['/usr/bin/python3','/tmp/lidar_controller']},
                       {'argv':['/bin/sh',app['argv'][1]]}, {'start_ticks':''}):
            with self.subTest(change=change):
                self.assertTrue(p.select_targets(graph, [dict(app,**change)],1000)[1])
        self.assertTrue(p.select_targets(graph, [app,dict(app,pid=24)],1000)[1])

    def test_pid_reuse_cannot_receive_term_or_kill(self):
        from robot.control_handoff import stop_target
        app = dict(pid=22, uid=1000, argv=['/usr/bin/python3','/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller'], start_ticks='42')
        for field, value in (('start_ticks','43'), ('argv',['/usr/bin/python3','/tmp/other']), ('uid',1001)):
            fake = FakeProc(dict(app, **{field:value}))
            with self.subTest(field=field), self.assertRaises(RuntimeError):
                stop_target(app, fake, lambda: None, timeout=0)
            self.assertEqual(fake.sent, [])

    def test_already_exited_target_is_not_an_identity_conflict(self):
        from robot.control_handoff import stop_target
        app=dict(pid=22,uid=1000,argv=['/usr/bin/python3','/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller'],start_ticks='42')
        for current in (None,dict(app,state='Z',argv=[]),dict(app,state='X',argv=[])):
            with self.subTest(current=current):
                fake=FakeProc(current)
                self.assertEqual(stop_target(app,fake,lambda:None,timeout=0),'terminated')
                self.assertEqual(fake.sent,[])

    def test_exit_during_signal_setup_or_heartbeat_read_is_normal(self):
        from robot.control_handoff import stop_target
        app=dict(pid=22,uid=1000,argv=['/usr/bin/python3','/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller'],start_ticks='42')
        fake=FakeProc(app)
        with patch.object(fake,'open_pidfd',side_effect=ProcessLookupError):
            self.assertEqual(stop_target(app,fake,lambda:None,timeout=0),'terminated')
        self.assertEqual(fake.sent,[])
        for current in (None,dict(app,state='Z',argv=[])):
            fake=FakeProc(app)
            def exit_while_reading_heartbeat():fake.identity=current
            self.assertEqual(stop_target(app,fake,exit_while_reading_heartbeat,timeout=0),'terminated')
            self.assertEqual(fake.sent,[]);self.assertEqual(fake.closed,[71])
        fake=FakeProc(app)
        with patch.object(fake,'send',side_effect=ProcessLookupError):
            self.assertEqual(stop_target(app,fake,lambda:None,timeout=0),'terminated')


    def test_every_signal_checks_heartbeat_and_identity_uses_pidfd(self):
        from robot.control_handoff import stop_target
        app = dict(pid=22, uid=1000, argv=['/usr/bin/python3','/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller'], start_ticks='42')
        fake=FakeProc(app); checks=[]
        stop_target(app, fake, lambda:checks.append('lease'), timeout=0)
        self.assertEqual(fake.sent, [(22,signal.SIGTERM,71),(22,9,71)])
        self.assertEqual(checks, ['lease','lease'])
        self.assertEqual(fake.closed, [71,71])
        fake=FakeProc(app)
        def deny(): raise RuntimeError('lease expired')
        with self.assertRaises(RuntimeError): stop_target(app,fake,deny,timeout=0)
        self.assertEqual(fake.sent,[])
        fake=FakeProc(app)
        def revoke_second():
            if fake.sent: raise RuntimeError('lease expired')
        with self.assertRaises(RuntimeError): stop_target(app,fake,revoke_second,timeout=0)
        self.assertEqual([x[1] for x in fake.sent], [signal.SIGTERM])

    def test_pid_reused_after_term_never_gets_kill(self):
        from robot.control_handoff import stop_target
        app = dict(pid=22, uid=1000, argv=['/usr/bin/python3','/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller'], start_ticks='42')
        fake=FakeProc(app)
        def lease():
            if fake.sent: fake.identity=dict(app,start_ticks='99')
        with self.assertRaises(RuntimeError): stop_target(app,fake,lease,timeout=0)
        self.assertEqual([x[1] for x in fake.sent], [signal.SIGTERM])

    def test_term_exit_can_clear_cmdline_before_proc_state_becomes_zombie(self):
        from robot.control_handoff import stop_target
        app=dict(pid=22,uid=1000,argv=['/usr/bin/python3','/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller'],start_ticks='42')
        fake=FakeProc(app);now=[0.]
        def send(pid,sig,fd):
            fake.sent.append((pid,sig,fd));fake.identity=dict(app,argv=[],state='R')
        def sleep(seconds):
            now[0]+=seconds;fake.identity=None
        fake.send=send
        self.assertEqual(stop_target(app,fake,lambda:None,timeout=1.,clock=lambda:now[0],sleep=sleep),'terminated')
        self.assertEqual([x[1] for x in fake.sent],[signal.SIGTERM])

    def test_proc_stat_comm_parentheses_and_fake_identity_reads(self):
        from robot.control_handoff import ProcFS
        with tempfile.TemporaryDirectory() as directory:
            base=Path(directory)/'22';base.mkdir()
            # Fields 3..21 precede starttime (22); comm contains spaces and parentheses.
            (base/'stat').write_text('22 (a tricky ) process) S ' + ' '.join(['0']*18) + ' 42 0',encoding='utf-8')
            (base/'status').write_text('Name:\ttest\nUid:\t1000\t1000\t1000\t1000\n',encoding='utf-8')
            (base/'cmdline').write_bytes(b'/usr/bin/python3\x00/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller\x00')
            process=ProcFS(directory,uid=1000).read(22)
            self.assertEqual(process['start_ticks'],'42')
            self.assertEqual(process['uid'],1000)
            self.assertEqual(process['argv'][1],'/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller')

    def test_launch_respawn_true_or_dynamic_blocks_but_comments_do_not(self):
        from robot.control_handoff import launch_source_check
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'app.launch.py'
            for source, denied in (('Node(respawn=True)',True),('Node(respawn=flag)',True),
                                   ('Node(respawn=False) # respawn=True',False)):
                path.write_text(source,encoding='utf-8')
                records,conflicts=launch_source_check([str(path)])
                self.assertEqual(bool(conflicts),denied)
                self.assertEqual(records[str(path)]['source'],source)

    def test_inspect_cli_read_only_json_and_apply_preflight_no_partial_stop(self):
        import robot.control_handoff as h
        app=dict(pid=22,uid=1000,argv=['/usr/bin/python3','/home/ubuntu/ros2_ws/install/app/lib/app/lidar_controller'],start_ticks='42')
        graph=self.graph();graph['/controller/cmd_vel']=[dict(name='lidar_app',namespace='/',type='geometry_msgs/msg/Twist')]
        fake=FakeProc(app);fake.uid=1000;fake.inventory=lambda:[app]
        node=types.SimpleNamespace(destroy_node=lambda:None)
        ros=types.ModuleType('rclpy');ros.init=lambda:None;ros.ok=lambda:True;ros.shutdown=lambda:None
        ros_node=types.ModuleType('rclpy.node');ros_node.Node=lambda name:node
        modules={'rclpy':ros,'rclpy.node':ros_node}
        with patch.dict('sys.modules',modules),patch.object(h,'ProcFS',return_value=fake),\
                patch.object(h,'snapshot',return_value=(graph,[])),patch.object(h,'_spin_for'),\
                patch.object(h,'launch_source_check',return_value=({},[])):
            output=io.StringIO()
            with contextlib.redirect_stdout(output): code=h.main([])
            self.assertEqual(code,0);self.assertTrue(json.loads(output.getvalue())['ready'])
            self.assertEqual(fake.sent,[]);self.assertEqual(fake.closed,[])
            fake.identity=dict(app,start_ticks='99')
            output=io.StringIO()
            with patch.object(h,'read_heartbeat',return_value={'run_id':'abc'}),contextlib.redirect_stdout(output):
                code=h.main(['--apply','--heartbeat','/fake/heartbeat.json','--run-id','abc'])
            self.assertNotEqual(code,0);self.assertFalse(json.loads(output.getvalue())['ready'])
            self.assertEqual(fake.sent,[])

    def test_apply_requires_explicit_heartbeat_before_ros_or_process_adapter(self):
        import robot.control_handoff as h
        with patch.object(h,'ProcFS',side_effect=AssertionError('must not inspect processes')):
            output=io.StringIO()
            with contextlib.redirect_stdout(output): code=h.main(['--apply'])
            self.assertEqual(code,2)
            self.assertEqual(json.loads(output.getvalue())['conflicts'],['apply_requires_heartbeat'])

    def test_driver_direct_stop_and_preexisting_namespaced_guard_are_refused(self):
        from robot.control_handoff import stop_target
        from robot.control_ownership import node_conflicts
        driver=dict(pid=22,uid=1000,argv=['/usr/bin/python3','/home/ubuntu/ros2_ws/install/controller/lib/controller/odom_publisher'],start_ticks='42')
        fake=FakeProc(driver)
        with self.assertRaises(RuntimeError): stop_target(driver,fake,lambda:None,timeout=0)
        self.assertEqual(fake.sent,[])
        self.assertTrue(node_conflicts([('corridor_velocity_guard','/other')]))



class FakeProc:
    def __init__(self,identity): self.identity=identity;self.sent=[];self.closed=[]
    def read(self,pid): return copy.deepcopy(self.identity)
    def open_pidfd(self,pid): return 71
    def close_pidfd(self,fd): self.closed.append(fd)
    def send(self,pid,sig,fd): self.sent.append((pid,sig,fd))
    def alive(self,pid): return True


if __name__=='__main__': unittest.main()
