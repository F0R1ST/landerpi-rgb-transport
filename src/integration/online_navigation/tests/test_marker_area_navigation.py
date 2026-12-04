import json,unittest
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import test_dropoff_area_search as dropoff_fixture


class MarkerAreaNavigationTests(unittest.TestCase):
    def test_confirmed_marker_loss_sweeps_sideways_instead_of_cruising_forward(self):
        helper=dropoff_fixture.DropoffAreaTests();n=helper.setup_node(resume=False)
        n.cfg=replace(n.cfg,require_sdk_alignment=True)
        n.buffer=NS(lookup_transform=Mock(return_value=object()),transform=Mock())
        for i in range(n.cfg.confirmation_frames):
            now=10.+i*.1
            n.get_clock=lambda now=now:NS(now=lambda:NS(nanoseconds=int(now*1e9),to_msg=lambda:object()))
            value=dict(session_id='session',operation='dropoff',kind='concentric_target',color='red',
                target_id='target_red',confidence=.95,header=dict(stamp=dict(sec=10,nanosec=i*100000000),frame_id=n.world_frame),
                position=dict(x=.6,y=.1,z=0.))
            with (patch.object(helper.f.module.time,'monotonic',return_value=1.+i*.1),
                  patch.object(helper.f.module,'Time',NS(from_msg=lambda m:m)),
                  patch.object(helper.f.module,'transform_matrix',return_value=None),
                  patch.object(helper.f.module,'alignment_goal',side_effect=ValueError('temporary_pose_gap'))):
                n.on_observation(NS(data=json.dumps(value)))
        self.assertEqual(n.tracker.target_id,'target_red')
        self.assertTrue(n.tracker.confirmed)
        helper.f.tick(2.)
        self.assertEqual(n.last_goal_kind,'dropoff_search')
        p=n.nav.sent[-1].pose.pose.position
        self.assertAlmostEqual(p.x,0.);self.assertAlmostEqual(abs(p.y),.4)

    def observe_candidate(self,helper,n,i):
        now=10.+i*.1
        n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(now*1e9),to_msg=lambda:object()))
        value=dict(session_id='session',operation='dropoff',kind='concentric_target',color='red',
            target_id='target_red',confidence=.95,
            header=dict(stamp=dict(sec=10,nanosec=i*100000000),frame_id=n.world_frame),
            position=dict(x=.6,y=.1,z=0.))
        with patch.object(helper.f.module.time,'monotonic',return_value=1.+i*.1):
            n.on_observation(NS(data=json.dumps(value)))

    def test_unconfirmed_candidate_loss_keeps_forward_search(self):
        helper=dropoff_fixture.DropoffAreaTests();n=helper.setup_node(resume=False)
        self.observe_candidate(helper,n,0)
        self.assertEqual(n.tracker.target_id,'target_red')
        self.assertFalse(n.tracker.confirmed)
        self.assertIsNone(n.mission.dropoff_origin)
        helper.f.tick(2.)
        self.assertEqual(n.last_goal_kind,'search')
        p=n.nav.sent[-1].pose.pose.position
        self.assertGreater(p.x,0.);self.assertAlmostEqual(p.y,0.)

    def test_confirmed_observations_do_not_move_the_sweep_center(self):
        helper=dropoff_fixture.DropoffAreaTests();n=helper.setup_node(resume=False)
        for i in range(n.cfg.confirmation_frames):
            self.observe_candidate(helper,n,i)
        self.assertTrue(n.tracker.confirmed)
        origin=n.mission.dropoff_origin
        self.assertEqual(origin,(0.,0.))
        n.pose=lambda:(0.,.2,0.)
        self.observe_candidate(helper,n,n.cfg.confirmation_frames)
        self.assertEqual(n.mission.dropoff_origin,origin)
        goal=n.mission.dropoff_search_goal(n.pose(),n.lane)
        self.assertAlmostEqual(goal.y,.4)

    def test_marker_area_triggers_stop_without_requiring_two_cm_center_error(self):
        from corridor.grid import Goal
        helper=dropoff_fixture.DropoffAreaTests();n=helper.setup_node(resume=False)
        n.cfg=replace(n.cfg,require_sdk_alignment=True)
        n.buffer=NS(lookup_transform=Mock(return_value=object()))
        for i in range(3):
            now=10.+i*.1;mono=1.+i*.1
            n.get_clock=lambda now=now:NS(now=lambda:NS(nanoseconds=int(now*1e9)))
            value=dict(session_id='session',operation='dropoff',kind='concentric_target',color='red',
                target_id='red',confidence=.95,header=dict(stamp=dict(sec=10,nanosec=i*100000000),frame_id=n.world_frame),
                position=dict(x=.3,y=.02,z=0.),sdk_alignment=dict(placement_tolerance_m=.06))
            with (patch.object(helper.f.module.time,'monotonic',return_value=mono),
                  patch.object(helper.f.module,'Time',NS(from_msg=lambda m:m)),
                  patch.object(helper.f.module,'transform_matrix',return_value=None),
                  patch.object(helper.f.module,'alignment_goal',return_value=(Goal(.1,0.,0.,()),.045))):
                n.on_observation(NS(data=json.dumps(value)))
        self.assertEqual(n.mission.state,'STOPPING_DROPOFF')

    def test_stopped_work_bridge_accepts_the_same_area_limit(self):
        from test_transport_bridge_alignment import load_bridge
        from test_arm_protocol import context
        module=load_bridge();n=module.TransportBridge.__new__(module.TransportBridge)
        status,_=context('dropoff');request=status['request'];n.now=lambda:100.
        n.marker={**request,'kind':'color_marker','aligned':True,'stamp':100.,
                  'position_sdk_m':[.25,.01,0.],'placement_tolerance_m':.06}
        self.assertEqual(n.marker_ready(request),'')
        n.marker['placement_tolerance_m']=.03
        self.assertEqual(n.marker_ready(request),'marker_not_aligned_to_release')
