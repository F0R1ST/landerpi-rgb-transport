"""Pickup-area searches stay lateral until the full three-color load is ready."""
import json,math,unittest
import numpy as np
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import patch
from corridor.transport_batch import BatchMission,BatchTargetTracker
from corridor.straight_navigation import StraightNavigation
from corridor.grid import Corridor
from corridor.grid import Grid,Goal
from corridor.settings import Settings
from corridor.visual_targets import parse_observation
from test_visual_targets import observation
import test_visual_navigation as fixture

class PickupAreaTests(unittest.TestCase):
    def setup_node(self,stored):
        self.f=fixture.VisualCoordinatorTests();self.f.setUp();n=self.f.n
        n.cfg=replace(n.cfg,straight_visual=True,enforce_corridor_width=False,approach_goal_tolerance=.01,approach_stop_margin=.03)
        n.mission_mode='three_color';n.mission=BatchMission(n.cfg,'session');n.mission.start(0.)
        n.mission.stored=set(stored);n.tracker=BatchTargetTracker(n.cfg,n.mission);n.tracker.set_operation('pickup')
        n.lane=replace(n.lane,enforce_width=False);n.grid=None;n.nav.terminal('CANCELED');n.last_goal=None
        return n

    def test_blocked_sweep_reverses_side_without_forward_detour(self):
        n=self.setup_node({'green'});n.grid=Grid(10,10,.1,0.,0.,0.,(0,)*100)
        with (patch('corridor.straight_route.obstructed',side_effect=lambda g,p,t,f:t.y>0),
              patch('corridor.straight_route.translation_path',return_value=None) as paths,
              patch.object(self.f.module,'choose_costmap_goal',return_value=Goal(.3,.5,0.,())) as fallback):
            self.f.tick(1.)
        p=n.nav.sent[-1].pose.pose.position
        self.assertAlmostEqual(p.x,0.);self.assertLess(p.y,0.)
        paths.assert_not_called();fallback.assert_not_called()

    def test_both_sides_blocked_holds_instead_of_cruising_forward(self):
        n=self.setup_node({'blue'});n.grid=Grid(10,10,.1,0.,0.,0.,(0,)*100)
        with (patch('corridor.straight_route.obstructed',return_value=True),
              patch('corridor.straight_route.translation_path',return_value=None),
              patch.object(self.f.module,'choose_costmap_goal',return_value=Goal(.3,.5,0.,()))):
            self.f.tick(1.)
        self.assertFalse(n.nav.sent)
        self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])

    def test_sweep_uses_short_lateral_waypoints_within_same_row(self):
        n=self.setup_node({'green'});self.f.tick(1.)
        p=n.nav.sent[-1].pose.pose.position
        self.assertAlmostEqual(p.x,0.);self.assertAlmostEqual(abs(p.y),.2)

    def test_partial_load_search_goal_is_sideways_not_forward(self):
        for stored in ({'blue'},{'green'},{'blue','green'}):
            with self.subTest(stored=stored):
                n=self.setup_node(stored);self.f.tick(1.)
                p=n.nav.sent[-1].pose.pose.position
                self.assertAlmostEqual(p.x,0.);self.assertNotEqual(p.y,0.)
                self.assertEqual(n.last_goal_kind,'pickup_search')

    def test_repeated_sweeps_stay_on_pickup_line_for_rotated_route(self):
        n=self.setup_node({'blue'});position=[1.,2.,math.pi/3];commands=[]
        n.lane=Corridor(0.,0.,position[2],5.,.2,.5,False)
        n.pose=lambda:tuple(position);n.health=lambda now:(tuple(position),'')
        n.nav=StraightNavigation(n.cfg,n.pose,lambda:(True,0.),lambda *v:commands.append(v))
        origin=n.lane.project(*position[:2]);seen=[]
        for tick in range(850):
            self.f.tick(1+tick*.1)
            x,y,w=commands[-1];self.assertEqual(w,0.)
            self.assertLessEqual(math.hypot(x,y),.08+1e-10)
            position[0]+=(math.cos(position[2])*x-math.sin(position[2])*y)*.1
            position[1]+=(math.sin(position[2])*x+math.cos(position[2])*y)*.1
            along,side=n.lane.project(*position[:2]);seen.append(side-origin[1])
            self.assertAlmostEqual(along,origin[0],places=7)
            self.assertLessEqual(abs(side-origin[1]),.201)
        self.assertGreater(max(seen),.185);self.assertLess(min(seen),-.185)
        directions=[1 if b>a else -1 for a,b in zip(seen,seen[1:]) if abs(b-a)>1e-6]
        self.assertGreaterEqual(sum(a!=b for a,b in zip(directions,directions[1:])),4)

    def test_discovery_stops_lateral_search_before_existing_approach(self):
        n=self.setup_node({'blue'});self.f.tick(1.)
        obs=parse_observation(observation(stamp=1.1,color='green'),'session','pickup',1.1,n.cfg)
        n.tracker.receive(obs,(.5,.2),1.1,1.1);self.f.tick(1.1)
        self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])
        n.nav.terminal('CANCELED')
        for t in (1.2,1.3):
            obs=parse_observation(observation(stamp=t,color='green'),'session','pickup',t,n.cfg)
            n.tracker.receive(obs,(.5,.2),t,t)
        self.f.tick(1.51);self.assertEqual(n.last_goal_kind,'approach')

    def test_empty_car_and_full_load_keep_forward_search(self):
        for loaded in (False,True):
            n=self.setup_node({'blue','green'} if loaded else set())
            if loaded:
                n.mission.red_held=True;n.mission._enter('TO_DROPOFF',0.)
                n.cargo_status=dict(session_id='session',active=True,healthy=True,stamp=10.)
                n.tracker.set_operation('dropoff')
            self.f.tick(1.)
            p=n.nav.sent[-1].pose.pose.position
            self.assertGreater(p.x,0.);self.assertEqual(p.y,0.)

    def test_first_completed_pickup_records_origin_and_red_completion_releases_it(self):
        n=self.setup_node(set());n.mission.state='WAIT_PICKUP';n.mission.entered_at=1.
        n.mission.request=dict(session_id='session',request_id='blue',operation='pickup',color='blue',target_id='blue')
        result={**n.mission.request,'success':True,'simulated':False,'grasp_verified':True,'transport_safe':True,'evidence_ref':'fixture://only'}
        with patch.object(self.f.module.time,'monotonic',return_value=1.1):
            n.on_result(NS(data=json.dumps(result)))
        self.assertEqual(n.mission.pickup_origin,(0.,0.))
        n.pose=lambda:(.02,-.3,0.)
        n.mission.state='WAIT_PICKUP';n.mission.entered_at=2.
        n.mission.request=dict(session_id='session',request_id='green',operation='pickup',color='green',target_id='green')
        result={**result,**n.mission.request}
        with patch.object(self.f.module.time,'monotonic',return_value=2.1):
            n.on_result(NS(data=json.dumps(result)))
        self.assertEqual(n.mission.pickup_origin,(.02,-.3))
        n.mission.stored.add('green');n.mission.red_held=True;n.mission._enter('TO_DROPOFF',1.)
        self.assertIsNone(n.mission.pickup_search_goal((0.,0.,0.),n.lane))
