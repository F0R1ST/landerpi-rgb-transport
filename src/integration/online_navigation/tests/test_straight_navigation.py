"""Real straight-motion policy with fake odometry/output, no ROS or actuators."""
import math,unittest
from types import SimpleNamespace as NS
from corridor.settings import Settings
from corridor.straight_navigation import StraightNavigation

def goal(x,y=0.):
    return NS(pose=NS(pose=NS(position=NS(x=x,y=y),orientation=NS(z=0.,w=1.))))

class StraightNavigationTests(unittest.TestCase):
    def setUp(self):
        self.pose=[0.,0.,0.];self.sample=(True,0.);self.commands=[]
        self.cfg=Settings(straight_visual=True)
        self.n=StraightNavigation(self.cfg,lambda:tuple(self.pose),lambda:self.sample,
                                  lambda x,y,w:self.commands.append((x,y,w)))

    def test_no_visible_target_moves_forward_without_a_planner(self):
        self.n.kind='search';self.assertTrue(self.n.send(goal(.8),0.))
        self.n.tick(.1)
        self.assertEqual(self.commands[-1],(.08,0.,0.))
        self.assertTrue(self.n.active)

    def test_configured_fifteen_cm_search_is_not_capped_at_old_speed(self):
        self.n.cfg=Settings(straight_visual=True,max_linear=.15)
        self.n.send(goal(.8),0.);self.n.tick(.1)
        self.assertEqual(self.commands[-1],(.15,0.,0.))
        self.n.route=((0.,0.),(.2,.2),(.8,.2))
        self.n.replace(goal(.8,.2),.2);self.n.tick(.25)
        self.assertAlmostEqual(math.hypot(*self.commands[-1][:2]),.15)

    def test_discovery_cancels_search_until_fresh_odom_confirms_stop(self):
        self.n.kind='search';self.n.send(goal(.8),0.);self.n.tick(.1)
        self.n.cancel(.2);self.assertEqual(self.commands[-1],(0.,0.,0.))
        self.assertFalse(self.n.idle)
        self.sample=(False,.25);self.n.tick(.25)
        self.sample=(True,.3);self.n.tick(.3);self.n.tick(1.)
        self.assertFalse(self.n.idle)  # One old sample cannot finish settling.
        self.sample=(True,1.);self.n.tick(1.)
        self.assertTrue(self.n.idle);self.assertEqual(self.n.take_result(),'CANCELED')

    def test_both_colors_and_markers_approach_at_ten_cm_without_turns(self):
        self.n.cfg=Settings(straight_visual=True,max_linear=.15)
        self.n.kind='approach';self.n.send(goal(.2,.1),0.);self.n.tick(.1)
        x,y,w=self.commands[-1]
        self.assertAlmostEqual(math.hypot(x,y),.10);self.assertGreater(y,0);self.assertEqual(w,0.)
        self.pose[:]=[0.,0.,math.pi/2];self.n.tick(.2)
        self.assertEqual(self.commands[-1][2],0.)
        self.assertLess(self.commands[-1][1],0.)

    def test_pickup_and_dropoff_lateral_search_use_eight_cm(self):
        self.n.cfg=Settings(straight_visual=True,max_linear=.15)
        for kind in ('pickup_search','dropoff_search'):
            with self.subTest(kind=kind):
                self.n.kind=kind;self.n.replace(goal(0.,.4),0.);self.n.tick(.1)
                x,y,w=self.commands[-1]
                self.assertAlmostEqual(x,0.);self.assertAlmostEqual(y,.08)
                self.assertEqual(w,0.)

    def test_updated_speed_limits_keep_existing_near_goal_slowdown(self):
        self.n.cfg=Settings(straight_visual=True,max_linear=.15,approach_goal_tolerance=.01)
        for kind in ('search','approach','pickup_search','dropoff_search'):
            with self.subTest(kind=kind):
                self.n.kind=kind;self.n.replace(goal(.02),0.);self.n.tick(.1)
                self.assertAlmostEqual(math.hypot(*self.commands[-1][:2]),.04)

    def test_updated_speeds_still_respect_lower_configured_global_limit(self):
        self.n.cfg=Settings(straight_visual=True,max_linear=.06)
        for kind in ('search','approach','pickup_search','dropoff_search'):
            with self.subTest(kind=kind):
                self.n.kind=kind;self.n.replace(goal(.2,.1),0.);self.n.tick(.1)
                self.assertAlmostEqual(math.hypot(*self.commands[-1][:2]),.06)

    def test_arrival_and_cancel_send_zero_and_do_not_start_new_search(self):
        self.n.kind='approach';self.n.send(goal(.2,.1),0.)
        self.pose[:]=[.2,.1,0.];self.n.tick(1.)
        self.assertTrue(self.n.idle);self.assertEqual(self.n.take_result(),'SUCCEEDED')
        self.n.tick(2.);self.assertEqual(self.commands[-1],(0.,0.,0.))

    def test_send_cannot_skip_the_discovery_stop(self):
        self.n.send(goal(.8),0.);self.n.cancel(.1)
        self.assertFalse(self.n.send(goal(.2),.2))
        self.assertEqual(self.commands[-1],(0.,0.,0.))

    def test_rolling_approach_does_not_return_to_the_current_grid_cell_center(self):
        self.pose[0]=.185;self.n.kind='approach'
        for tick in range(1000):
            now=tick*.05
            if tick%10==0:
                center=(math.floor(self.pose[0]/.05)+.5)*.05
                # The grid route starts at the cell containing the current pose.
                self.n.route=tuple((center+i*.05,0.) for i in range(1+math.ceil((.8-center)/.05)))
                self.n.replace(goal(.8),now)
            self.n.tick(now)
            self.pose[0]+=self.commands[-1][0]*.05
            if self.pose[0]>.6:break
        self.assertGreater(self.pose[0],.6)

if __name__=='__main__':unittest.main()
