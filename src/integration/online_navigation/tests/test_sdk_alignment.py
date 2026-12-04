import unittest
import numpy as np
from corridor.sdk_alignment import alignment_goal

class AlignmentTests(unittest.TestCase):
    def test_rejected_target_cannot_replace_precision_goal(self):
        import json
        from types import SimpleNamespace as NS
        from unittest.mock import Mock,patch
        from corridor.grid import Goal
        from corridor.mission import ObservationClock
        from corridor.settings import Settings
        from test_visual_navigation import load_coordinator
        module=load_coordinator();node=module.CorridorNode.__new__(module.CorridorNode)
        node.cfg=Settings(visual_targets_required=True,require_sdk_alignment=True)
        node.mission=NS(motion_requested=True,session_id='session',operation='pickup',entered_at=0)
        node.pose=lambda:(0,0,0);node.get_clock=lambda:NS(now=lambda:NS(nanoseconds=100_100_000_000))
        node.get_logger=lambda:Mock();node.buffer=NS(lookup_transform=Mock())
        node.observation_clock=ObservationClock(.5);node.lane=NS(contains=lambda *args:True)
        node.tracker=NS(set_operation=lambda op:None,receive=lambda *args:False)
        old=Goal(.2,0,0,());node.precision_goal=old
        value=self.packet();value.update(session_id='session',operation='pickup',kind='color_block',
            color='blue',target_id='block_blue_01',confidence=.9)
        value['header']['frame_id']='map'
        with patch.object(module,'Time',NS(from_msg=lambda stamp:None)),patch.object(module,'transform_matrix',return_value=np.eye(4)),patch.object(module,'alignment_goal',return_value=(Goal(.8,0,0,()),.1)) as calculate:
            node.on_observation(NS(data=json.dumps(value)))
            calculate.assert_not_called();self.assertEqual(node.precision_goal,old)
    def test_distance_alone_cannot_trigger_work_when_sdk_alignment_failed(self):
        from corridor.mission import Mission
        from corridor.settings import Settings
        mission=Mission(Settings());mission.start(0.)
        for t in (.1,.2,.3,.4):
            self.assertFalse(mission.observe('pickup',.2,0,t,t,alignment_ok=False))
        self.assertEqual(mission.state,'TO_PICKUP')
    def packet(self):
        return {'sdk_alignment':{'sdk_from_camera':np.eye(4).tolist(),'position_sdk_m':[.3052081,.0106332,.04],
                                'physical_stamp':100.05},
                'position':{'x':.3052081,'y':.0106332,'z':.04},
                'header':{'stamp':{'sec':100,'nanosec':0}}}
    def test_goal_uses_rotation_between_sdk_and_map(self):
        transform=np.eye(4);transform[:2,:2]=[[0,-1],[1,0]]
        goal,error=alignment_goal(self.packet(),transform,(1,2,.3),100.1)
        self.assertAlmostEqual(goal.x,1);self.assertAlmostEqual(goal.y,2.1)
        self.assertAlmostEqual(error,.1);self.assertAlmostEqual(goal.yaw,.3)
    def test_stale_physical_pose_invalid_matrix_or_mislabeled_point_rejected(self):
        for name in ('stale','matrix','point'):
            value=self.packet()
            if name=='stale':value['sdk_alignment']['physical_stamp']=99.
            if name=='matrix':value['sdk_alignment']['sdk_from_camera'][0][0]=2
            if name=='point':value['sdk_alignment']['position_sdk_m'][0]=5
            with self.assertRaises(ValueError):alignment_goal(value,np.eye(4),(0,0,0),100.1)
    def test_only_an_aligned_target_can_finish_arrival(self):
        value=self.packet();value['position']['x']=.2052081
        value['sdk_alignment']['position_sdk_m'][0]=.2052081
        _,error=alignment_goal(value,np.eye(4),(0,0,0),100.1)
        self.assertLess(error,.001)
