import json,math,unittest
from types import SimpleNamespace as NS
from unittest.mock import patch
from corridor.grid import Corridor
from corridor.settings import Settings
from corridor.transport_batch import BatchMission
from corridor.visual_targets import parse_observation
from test_visual_targets import observation
import test_dropoff_area_search as fixture


class MarkerSurveyTests(unittest.TestCase):
    def mission(self):
        m=BatchMission(Settings(straight_visual=True,require_work_verification=False))
        m.stored={'blue','green'};m.red_held=True;m.state='WAIT_DROPOFF'
        m.request=dict(session_id=m.session_id,request_id='red',operation='dropoff',color='red',target_id='red')
        return m

    def release_red(self,m,survey):
        self.assertTrue(m.result({**m.request,'success':True,'marker_survey':survey},1.))

    def test_red_release_remembers_rotated_sdk_offsets_in_world_frame(self):
        m=self.mission();self.release_red(m,dict(base_pose=[1,2,math.pi/2],
            positions_sdk_m={'blue':[.2052081,-.5893668,0],'green':[.2052081,.3106332,0]}))
        self.assertAlmostEqual(m.marker_positions['blue'][0],1.6)
        self.assertAlmostEqual(m.marker_positions['blue'][1],2.)
        self.assertAlmostEqual(m.marker_positions['green'][0],.7)
        self.assertEqual(m.delivered,{'red'})

    def test_goal_goes_directly_toward_recorded_color_beyond_old_sweep_extent(self):
        m=self.mission();self.release_red(m,dict(base_pose=[0,0,0],
            positions_sdk_m={'blue':[.2052081,-.6893668,0]}))
        goal=m.dropoff_search_goal((0,0,0),Corridor(0,0,0,5,.2,.5,False))
        self.assertAlmostEqual(goal.x,0.);self.assertAlmostEqual(goal.y,-.7)
        self.assertEqual(m.eligible('dropoff'),{'blue'})

    def test_directed_motion_preserves_delivery_row_for_rotated_lane(self):
        m=self.mission();self.release_red(m,dict(base_pose=[1,2,math.pi/3],
            positions_sdk_m={'green':[.7,.4106332,0]}))
        lane=Corridor(0,0,math.pi/3,5,.2,.5,False)
        g=m.dropoff_search_goal((1,2,math.pi/3),lane)
        self.assertAlmostEqual(lane.project(g.x,g.y)[0],lane.project(1,2)[0])
        self.assertAlmostEqual(lane.project(g.x,g.y)[1]-lane.project(1,2)[1],.4)

    def test_unrecorded_colors_keep_existing_search_and_completed_colors_are_excluded(self):
        m=self.mission();self.release_red(m,dict(base_pose=[0,0,0],positions_sdk_m={}))
        g=m.dropoff_search_goal((0,0,0),Corridor(0,0,0,5,.2,.5,False))
        self.assertAlmostEqual(abs(g.y),.4)
        self.assertEqual(m.eligible('dropoff'),{'blue','green'})
        m.marker_positions={'blue':(0,-.6),'green':(0,.3)};m.delivered.add('green');m.stored.remove('green')
        m.choose_marker((0,.3,0));self.assertEqual(m.eligible('dropoff'),{'blue'})

    def test_reaching_guess_switches_to_local_search_without_repeated_return(self):
        m=self.mission();self.release_red(m,dict(base_pose=[0,0,0],positions_sdk_m={'blue':[.2052081,-.5893668,0]}))
        lane=Corridor(0,0,0,5,.2,.5,False)
        m.dropoff_search_goal((0,0,0),lane)
        first=m.dropoff_search_goal((0,-.6,0),lane)
        self.assertAlmostEqual(first.y,-.2)
        next_goal=m.dropoff_search_goal((0,-.5,0),lane)
        self.assertAlmostEqual(next_goal.y,first.y)

    def test_node_result_selects_recorded_target_before_rebuilding_tracker(self):
        f=fixture.DropoffAreaTests();n=f.setup_node();n.pose=lambda:(0,0,0)
        n.mission.state='WAIT_DROPOFF';n.mission.entered_at=1.
        n.mission.request=dict(session_id='session',request_id='red',operation='dropoff',color='red',target_id='red')
        result={**n.mission.request,'success':True,'simulated':False,'place_verified':True,
                'transport_safe':True,'evidence_ref':'fixture',
                'marker_survey':dict(base_pose=[0,0,0],positions_sdk_m={'green':[.2052081,.3106332,0]})}
        with patch.object(f.f.module.time,'monotonic',return_value=1.1):n.on_result(NS(data=json.dumps(result)))
        self.assertEqual(n.mission.eligible('dropoff'),{'green'})

    def test_blocked_remembered_position_keeps_existing_reverse_search(self):
        from corridor.grid import Grid,Goal
        f=fixture.DropoffAreaTests();n=f.setup_node(resume=False,delivered={'red'})
        n.mission.marker_positions={'blue':(0.,.6)}
        n.grid=Grid(10,10,.1,0.,0.,0.,(0,)*100)
        with (patch('corridor.straight_route.obstructed',side_effect=lambda g,p,t,foot:t.y>0),
              patch.object(f.f.module,'choose_costmap_goal',return_value=Goal(.3,.5,0.,())) as forward):
            f.f.tick(1.)
        self.assertLess(n.nav.sent[-1].pose.pose.position.y,0.)
        forward.assert_not_called()

    def test_live_marker_discovery_takes_over_directed_motion(self):
        f=fixture.DropoffAreaTests();n=f.setup_node(resume=False,delivered={'red'})
        n.mission.marker_positions={'green':(0.,.7)}
        f.f.tick(1.)
        self.assertEqual(n.mission.eligible('dropoff'),{'green'})
        self.assertAlmostEqual(n.nav.sent[-1].pose.pose.position.y,.7)
        for t in (1.1,1.2,1.3):
            obs=parse_observation(observation('dropoff','green','target_green',t),'session','dropoff',t,n.cfg)
            self.assertTrue(n.tracker.receive(obs,(.6,.1),t,t))
            if t==1.1:
                f.f.tick(t)
                self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])
                n.nav.terminal('CANCELED')
        f.f.tick(1.51)
        self.assertEqual(n.last_goal_kind,'approach')

if __name__=='__main__':unittest.main()
