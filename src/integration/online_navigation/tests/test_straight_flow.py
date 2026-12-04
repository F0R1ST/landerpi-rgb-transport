"""The pickup and marker paths share straight search and discovery stop."""
import unittest
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock
from corridor.settings import Settings
from corridor.safety import VelocityGate
from corridor.straight_navigation import StraightNavigation
from corridor.visual_targets import parse_observation
from test_visual_targets import observation
from configuration import build_collision_monitor_parameters
import test_visual_navigation as visual_fixture

class StraightCoordinatorTests(unittest.TestCase):
    def setUp(self):
        self.fixture=visual_fixture.VisualCoordinatorTests();self.fixture.setUp();self.n=self.fixture.n
        self.n.cfg=replace(self.n.cfg,straight_visual=True)
        self.n.raw_velocity_pub=Mock()

    def test_no_color_or_marker_can_still_start_forward_on_an_empty_map(self):
        for op in ('pickup','dropoff'):
            with self.subTest(operation=op):
                self.n.mission._enter('TO_'+op.upper(),0.)
                self.n.tracker.set_operation(op);self.n.grid=self.n.costmap=None
                self.n.nav.terminal('CANCELED');self.n.last_goal=None;self.n.next_plan_at=0.
                self.fixture.tick(1.)
                self.assertTrue(self.n.nav.sent)
                point=self.n.nav.sent[-1].pose.pose.position
                self.assertGreater(point.x,0.);self.assertEqual(point.y,0.)
                self.assertTrue(self.n.permit_pub.publish.call_args.args[0]['enabled'])

    def test_straight_health_needs_no_map_or_navigation_action_server(self):
        n=self.n;n.guard_ready=True;n.map_at=float('-inf');n.costmap=None
        n.odom_at=n.scan_at=n.guard_at=1.
        n.odom=NS(pose=NS(pose=NS(position=NS(x=0.,y=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))))
        n.client=NS(server_is_ready=lambda:False)
        n.pose=lambda:(0.,0.,0.)
        n.health=self.fixture.module.CorridorNode.health.__get__(n)
        self.assertEqual(n.health(1.),((0.,0.,0.),''))
        response=NS(success=False,message='')
        n.mission.state='IDLE';n.publish_map=Mock()
        import unittest.mock
        with unittest.mock.patch.object(self.fixture.module.time,'monotonic',return_value=1.):
            self.assertTrue(n.start(None,response).success)

    def test_blocks_and_matching_markers_stop_then_approach_with_real_adapter(self):
        for op in ('pickup','dropoff'):
            with self.subTest(operation=op):
                self.setUp();n=self.n;sample=[1.];commands=[]
                n.cfg=replace(n.cfg,max_linear=.15,approach_goal_tolerance=.01,approach_stop_margin=.03)
                n.mission.cfg=n.cfg;n.grid=None
                n.mission._enter('TO_'+op.upper(),0.)
                n.tracker.set_operation(op);n.tracker.selected_color='red'
                n.nav=StraightNavigation(n.cfg,n.pose,lambda:(True,sample[0]),lambda *v:commands.append(v))
                n.last_goal=None;self.fixture.tick(1.);sample[0]=1.05;self.fixture.tick(1.05)
                self.assertGreater(commands[-1][0],.03)
                for t in (1.1,1.2,1.3):
                    obs=parse_observation(observation(op,stamp=t),'session',op,t,n.cfg)
                    n.tracker.receive(obs,(1.,.1),t,t);sample[0]=t;self.fixture.tick(t)
                    self.assertEqual(commands[-1],(0.,0.,0.))
                    self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])
                    self.assertFalse(n.mission.request)
                sample[0]=1.5;self.fixture.tick(1.5)
                self.assertEqual(n.nav.state,'CANCELING')
                obs=parse_observation(observation(op,stamp=1.9),'session',op,1.9,n.cfg)
                n.tracker.receive(obs,(1.,.1),1.9,1.9)
                sample[0]=1.9;self.fixture.tick(1.9)
                sample[0]=1.95;self.fixture.tick(1.95)
                self.assertEqual(n.last_goal_kind,'approach')
                self.assertGreater(commands[-1][0],0.)
                self.assertLessEqual(__import__('math').hypot(*commands[-1][:2]),.10+1e-12)
                self.assertEqual(commands[-1][2],0.)
                self.assertFalse(n.mission.request)

    def test_discovery_at_search_arrival_still_waits_for_stopped_odom(self):
        n=self.n;sample=[(False,1.)];commands=[]
        n.cfg=replace(n.cfg,approach_goal_tolerance=.01,approach_stop_margin=.03)
        n.mission.cfg=n.cfg;n.grid=None
        n.nav=StraightNavigation(n.cfg,n.pose,lambda:sample[0],lambda *v:commands.append(v))
        n.nav.send(NS(pose=NS(pose=NS(position=NS(x=.005,y=0.),orientation=NS(z=0.,w=1.)))),1.)
        for t in (1.1,1.2,1.3):
            obs=parse_observation(observation(stamp=t),'session','pickup',t,n.cfg)
            n.tracker.receive(obs,(1.,0.),t,t);sample[0]=(False,t);self.fixture.tick(t)
            self.assertFalse(n.nav.active)
            self.assertEqual(commands[-1],(0.,0.,0.))
        sample[0]=(True,1.4);self.fixture.tick(1.4)
        sample[0]=(True,1.8);self.fixture.tick(1.8)
        self.assertFalse(n.nav.active)
        obs=parse_observation(observation(stamp=2.01),'session','pickup',2.01,n.cfg)
        n.tracker.receive(obs,(1.,0.),2.01,2.01)
        sample[0]=(True,2.01);self.fixture.tick(2.01)
        self.assertEqual(n.last_goal_kind,'approach');self.assertTrue(n.nav.active)

class PlanarForwardingTests(unittest.TestCase):
    def test_lateral_alignment_passes_same_deadman_and_has_no_rotation(self):
        gate=VelocityGate(Settings(straight_visual=True));gate.permit('run',True,1.)
        gate.command(.02,.2,1.01,lateral=.02)
        x,y,w=gate.output_planar(1.02,True)
        self.assertEqual((x,y,w),(.02,.02,0.))
        gate.permit('run',False,1.03)
        self.assertEqual(gate.output_planar(1.04,True),(0.,0.,0.))

    def test_collision_monitor_uses_coordinator_body_not_a_costmap(self):
        p=build_collision_monitor_parameters(Settings(straight_visual=True,robot_length=.372,robot_width=.2))
        self.assertEqual(p['FootprintApproach']['footprint_topic'],'/corridor/footprint')
        self.assertEqual(p['scan']['topic'],'/scan_raw')

if __name__=='__main__':unittest.main()
