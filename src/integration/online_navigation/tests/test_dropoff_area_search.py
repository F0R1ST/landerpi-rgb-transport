"""Near-target resumes and remaining deliveries search sideways, never cruise away."""
import json,math,unittest
from types import SimpleNamespace as NS
from unittest.mock import patch
from corridor.transport_batch import BatchMission,BatchTargetTracker
from corridor.straight_navigation import StraightNavigation
from corridor.grid import Corridor,Grid,Goal
from corridor.visual_targets import parse_observation
from test_visual_targets import observation
import test_pickup_area_search as pickup_fixture

class DropoffAreaTests(unittest.TestCase):
    def setup_node(self,resume=True,delivered=()):
        helper=pickup_fixture.PickupAreaTests();n=helper.setup_node({'blue','green'});self.f=helper.f
        checkpoint=dict(session_id='session',stored=['blue','green'],red_held=not bool(delivered),delivered=list(delivered))
        n.mission=BatchMission(n.cfg,resume=checkpoint) if resume else BatchMission(n.cfg,'session')
        if not resume:
            n.mission.stored={'blue','green'};n.mission.red_held=not bool(delivered)
            n.mission.delivered=set(delivered)
        n.mission.start(0.);n.mission._enter('TO_DROPOFF',0.)
        n.tracker=BatchTargetTracker(n.cfg,n.mission);n.tracker.set_operation('dropoff')
        n.cargo_status=dict(session_id='session',active=True,healthy=True,stamp=10.)
        return n

    def test_loaded_resume_searches_sideways_even_before_first_red_delivery(self):
        n=self.setup_node();self.f.tick(1.)
        p=n.nav.sent[-1].pose.pose.position
        self.assertAlmostEqual(p.x,0.);self.assertAlmostEqual(abs(p.y),.4)
        self.assertEqual(n.last_goal_kind,'dropoff_search')

    def test_loaded_resume_from_start_keeps_cargo_and_searches_forward(self):
        n=self.setup_node()
        checkpoint=dict(session_id='session',stored=['blue','green'],red_held=True,
                        delivered=[],near_dropoff=False)
        n.mission=BatchMission(n.cfg,resume=checkpoint);n.mission.start(0.)
        n.tracker=BatchTargetTracker(n.cfg,n.mission)
        self.assertFalse(n.mission.resume_near_dropoff)
        self.f.tick(1.)
        p=n.nav.sent[-1].pose.pose.position
        self.assertGreater(p.x,0.);self.assertAlmostEqual(p.y,0.)
        self.assertEqual(n.last_goal_kind,'search')
        self.assertTrue(n.mission.red_held);self.assertEqual(n.mission.stored,{'blue','green'})

    def test_red_delivered_searches_for_remaining_colors_on_same_row(self):
        n=self.setup_node(resume=False,delivered={'red'});self.f.tick(1.)
        p=n.nav.sent[-1].pose.pose.position
        self.assertAlmostEqual(p.x,0.);self.assertAlmostEqual(abs(p.y),.4)
        self.assertEqual(n.last_goal_kind,'dropoff_search')
        self.assertEqual(n.mission.eligible('dropoff'),{'blue','green'})

    def test_first_transport_from_fresh_pickup_keeps_forward_search(self):
        n=self.setup_node(resume=False);self.f.tick(1.)
        p=n.nav.sent[-1].pose.pose.position
        self.assertGreater(p.x,0.);self.assertAlmostEqual(p.y,0.)
        self.assertEqual(n.last_goal_kind,'search')

    def test_sweep_stays_within_forty_cm_and_reverses_at_eight_cm_per_second(self):
        n=self.setup_node(delivered={'red'});position=[1.,2.,math.pi/3];commands=[]
        n.lane=Corridor(0.,0.,position[2],5.,.2,.5,False)
        n.pose=lambda:tuple(position);n.health=lambda now:(tuple(position),'')
        n.nav=StraightNavigation(n.cfg,n.pose,lambda:(True,0.),lambda *v:commands.append(v))
        origin=n.lane.project(*position[:2]);seen=[]
        for tick in range(1650):
            self.f.tick(1+tick*.1)
            x,y,w=commands[-1];self.assertEqual(w,0.)
            self.assertLessEqual(math.hypot(x,y),.08+1e-10)
            position[0]+=(math.cos(position[2])*x-math.sin(position[2])*y)*.1
            position[1]+=(math.sin(position[2])*x+math.cos(position[2])*y)*.1
            along,side=n.lane.project(*position[:2]);seen.append(side-origin[1])
            self.assertAlmostEqual(along,origin[0],places=7)
            self.assertLessEqual(abs(side-origin[1]),.401)
        self.assertGreater(max(seen),.385);self.assertLess(min(seen),-.385)
        directions=[1 if b>a else -1 for a,b in zip(seen,seen[1:]) if abs(b-a)>1e-6]
        self.assertGreaterEqual(sum(a!=b for a,b in zip(directions,directions[1:])),3)

    def test_obstructed_side_reverses_without_forward_detour(self):
        n=self.setup_node(delivered={'red'});n.grid=Grid(10,10,.1,0.,0.,0.,(0,)*100)
        with (patch('corridor.straight_route.obstructed',side_effect=lambda g,p,t,f:t.y>0),
              patch('corridor.straight_route.translation_path') as paths,
              patch.object(self.f.module,'choose_costmap_goal',return_value=Goal(.3,.5,0.,())) as fallback):
            self.f.tick(1.)
        p=n.nav.sent[-1].pose.pose.position
        self.assertAlmostEqual(p.x,0.);self.assertAlmostEqual(p.y,-.4)
        paths.assert_not_called();fallback.assert_not_called()

    def test_discovery_stops_sweep_then_approaches_marker(self):
        n=self.setup_node();self.f.tick(1.)
        for t in (1.1,1.2,1.3):
            obs=parse_observation(observation('dropoff','red','target_red',t),'session','dropoff',t,n.cfg)
            self.assertTrue(n.tracker.receive(obs,(.6,.1),t,t))
            if t==1.1:
                self.f.tick(t)
                self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])
                n.nav.terminal('CANCELED')
        self.f.tick(1.51)
        self.assertEqual(n.last_goal_kind,'approach')

    def test_each_completed_dropoff_recenters_remaining_search_at_actual_pose(self):
        n=self.setup_node();n.pose=lambda:(.1,-.25,0.)
        n.mission.state='WAIT_DROPOFF';n.mission.entered_at=1.
        n.mission.request=dict(session_id='session',request_id='red-drop',operation='dropoff',color='red',target_id='target_red')
        result={**n.mission.request,'success':True,'simulated':False,'place_verified':True,'transport_safe':True,'evidence_ref':'fixture://only'}
        with patch.object(self.f.module.time,'monotonic',return_value=1.1):
            n.on_result(NS(data=json.dumps(result)))
        self.assertEqual(n.mission.dropoff_origin,(.1,-.25))
        self.assertEqual(n.mission.state,'TO_DROPOFF')
        self.assertFalse(n.mission.red_held)
        self.assertEqual(n.mission.delivered,{'red'})
        n.mission.state='WAIT_DROPOFF';n.mission.entered_at=2.
        n.mission.request=dict(session_id='session',request_id='blue-drop',operation='dropoff',color='blue',target_id='target_blue')
        n.pose=lambda:(.12,.23,0.)
        with patch.object(self.f.module.time,'monotonic',return_value=2.1):
            n.on_result(NS(data=json.dumps({**result,**n.mission.request})))
        self.assertEqual(n.mission.dropoff_origin,(.12,.23))
        self.assertEqual(n.mission.delivered,{'red','blue'})
