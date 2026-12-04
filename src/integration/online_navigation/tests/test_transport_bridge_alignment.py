import importlib.util,json,queue,sys,unittest,math
from pathlib import Path
from types import ModuleType,SimpleNamespace as NS
from unittest.mock import patch,Mock
from corridor.arm_protocol import identity
from test_arm_protocol import context

def load_bridge():
    def module(name,**values):
        m=ModuleType(name);m.__dict__.update(values);return m
    modules={'rclpy':module('rclpy'),'rclpy.node':module('rclpy.node',Node=object),
        'std_msgs.msg':module('std_msgs.msg',String=object),
        'corridor.ros_common':module('corridor.ros_common',LATCHED=None,json_message=lambda v:v,run=lambda *a:None)}
    spec=importlib.util.spec_from_file_location('corridor._bridge_test',Path(__file__).resolve().parents[1]/'corridor/transport_bridge.py')
    result=importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules,modules):spec.loader.exec_module(result)
    return result

class BridgeAlignmentTests(unittest.TestCase):
    def test_readiness_blip_preserves_stopped_base_lease(self):
        m=load_bridge();n=m.TransportBridge.__new__(m.TransportBridge)
        n.status,n.guard=context('pickup');n.guard['ready']=False
        n.status['input_issue']='velocity_guard_not_ready'
        n.preview=False;n.now=lambda:100.;n.origin=[0.,0.,0.]
        self.assertEqual(n.stopped(n.status['request']),'')

    def test_subdegree_imu_heading_change_does_not_abort_stopped_arm_work(self):
        m=load_bridge();n=m.TransportBridge.__new__(m.TransportBridge)
        n.status,n.guard=context('pickup');n.guard['session_id']='session'
        n.preview=False;n.now=lambda:100.;n.origin=[0.,0.,0.]
        n.status['odom_pose']=[0.,0.,math.radians(.75)]
        self.assertEqual(n.stopped(n.status['request']),'')

    def test_larger_rotation_or_translation_still_interrupts_arm_work(self):
        m=load_bridge();n=m.TransportBridge.__new__(m.TransportBridge)
        n.status,n.guard=context('pickup');n.guard['session_id']='session'
        n.preview=False;n.now=lambda:100.;n.origin=[0.,0.,0.]
        for pose in ([.006,0.,0.],[0.,0.,math.radians(2.1)]):
            n.status['odom_pose']=pose
            self.assertEqual(n.stopped(n.status['request']),'base_changed_during_transfer')

    def test_delayed_current_marker_is_awaited_before_work_is_reserved(self):
        m=load_bridge();n=m.TransportBridge.__new__(m.TransportBridge)
        n.status,n.guard=context('dropoff');n.guard['session_id']='session'
        n.marker={};n.now=lambda:100.;n.preview=False;n.origin=None;n.active=None
        n.seen=set();n.completed=queue.Queue();n.identity=identity;n.key=lambda r:'one-job'
        n.gate=lambda *a:'gate.json';n.info=Mock();n.results=Mock();n.worker=Mock()
        with patch.object(m.threading,'Thread') as thread:
            n.tick();self.assertFalse(n.seen);thread.assert_not_called()
            req=n.status['request'];n.marker=dict(kind='color_marker',aligned=True,stamp=100.,
                session_id=req['session_id'],request_id=req['request_id'],target_id=req['target_id'],
                color=req['color'],position_sdk_m=[.2052081,.0106332,.04])
            n.tick();self.assertEqual(n.seen,{'one-job'});thread.assert_called_once()
