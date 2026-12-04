import copy
import math
import unittest

from corridor.settings import Settings
from corridor.grid import Corridor
from corridor import visual_targets as visual
from configuration import build_corridor_parameters
from test_parameters import vendor


def observation(operation='pickup', color='red', target_id='block-1', stamp=10.):
    return dict(session_id='session', operation=operation,
                kind='color_block' if operation == 'pickup' else 'concentric_target',
                color=color, target_id=target_id, confidence=.95,
                header={'stamp': {'sec': int(stamp), 'nanosec': round((stamp % 1)*1e9)},
                        'frame_id': 'map'}, position={'x': 1., 'y': 0., 'z': .03})


class VisualTargetTests(unittest.TestCase):
    def setUp(self):
        self.cfg = Settings.from_dict(dict(visual_targets_required=True,
            robot_length=.3, robot_width=.2, clearance_margin=.02, half_width=.2))

    def test_schema_rejects_wrong_session_kind_color_and_nonfinite_position(self):
        good = observation()
        self.assertEqual(visual.parse_observation(good, 'session', 'pickup', 10.1, self.cfg).color, 'red')
        for key, value in [('session_id', 'old'), ('operation', 'dropoff'), ('kind', 'concentric_target'),
                           ('color', 'yellow'), ('confidence', True), ('confidence', .2), ('target_id', '')]:
            bad = copy.deepcopy(good); bad[key] = value
            with self.assertRaises(ValueError):
                visual.parse_observation(bad, 'session', 'pickup', 10.1, self.cfg)
        for x in (float('nan'), float('inf'), True):
            bad = copy.deepcopy(good); bad['position']['x'] = x
            with self.assertRaises(ValueError):
                visual.parse_observation(bad, 'session', 'pickup', 10.1, self.cfg)
        for now in (9.9, 11.):
            with self.assertRaises(ValueError):
                visual.parse_observation(good, 'session', 'pickup', now, self.cfg)

    def feed(self, tracker, stamp, operation='pickup', color='red', ident='block-1', xy=(1.,0.)):
        msg=visual.parse_observation(observation(operation,color,ident,stamp), 'session', operation, stamp, self.cfg)
        return tracker.receive(msg, xy, stamp, stamp)

    def test_three_unique_frames_lock_color_and_loss_releases_for_search(self):
        t=visual.TargetTracker(self.cfg);t.set_operation('pickup')
        self.assertEqual(t.mode(10), 'SEARCHING')
        for stamp in (10.,10.1):self.feed(t,stamp)
        self.assertFalse(t.confirmed)
        self.feed(t,10.1)
        self.assertFalse(t.confirmed)
        self.feed(t,10.2)
        self.assertEqual(t.mode(10.2),'APPROACHING')
        self.assertEqual(t.selected_color,'red')
        self.assertEqual(t.mode(11.),'SEARCHING')
        self.assertFalse(t.confirmed);self.assertIsNone(t.xy)
        self.feed(t,11.);self.assertEqual(t.mode(11.),'CONFIRMING')
        self.feed(t,11.1);self.feed(t,11.2)
        self.assertEqual(t.mode(11.2),'APPROACHING')

    def test_first_candidate_holds_search_while_waiting_for_confirmation(self):
        t=visual.TargetTracker(self.cfg);t.set_operation('pickup')
        self.feed(t,10.)
        self.assertEqual(t.mode(10.),'CONFIRMING')
        self.assertFalse(t.confirmed)
        self.assertEqual(t.mode(10.2),'CONFIRMING')

    def test_unconfirmed_candidate_loss_resumes_search_and_releases_identity(self):
        t=visual.TargetTracker(self.cfg);t.set_operation('pickup')
        self.feed(t,10.)
        self.assertEqual(t.mode(12.),'SEARCHING')
        self.assertIsNone(t.target_id)
        self.assertIsNone(t.xy)
        self.assertEqual(t.count,0)
        for stamp in (12.,12.1,12.2):self.feed(t,stamp,color='blue',ident='block-blue')
        self.assertEqual(t.mode(12.2),'APPROACHING')
        self.assertEqual(t.selected_color,'blue')
        t.set_operation('dropoff')
        self.assertEqual(t.mode(12.3),'SEARCHING')

    def test_dropoff_unconfirmed_loss_preserves_selected_cargo_color(self):
        t=visual.TargetTracker(self.cfg);t.selected_color='red';t.set_operation('dropoff')
        self.feed(t,10.,operation='dropoff',ident='ring-red')
        self.assertEqual(t.mode(11.),'SEARCHING')
        self.assertIsNone(t.target_id)
        self.assertEqual(t.selected_color,'red')

    def test_wrong_color_identity_and_position_jump_do_not_refresh_lock(self):
        t=visual.TargetTracker(self.cfg);t.set_operation('pickup')
        for stamp in (10.,10.1,10.2):self.feed(t,stamp)
        self.assertFalse(self.feed(t,10.3,color='blue'))
        self.assertFalse(self.feed(t,10.4,ident='block-2'))
        self.assertFalse(self.feed(t,10.5,xy=(2.,0.)))
        self.assertEqual(t.mode(10.8),'SEARCHING')
        # The single-cycle tracker must keep the loaded color on stage change.
        t.selected_color='red'
        t.set_operation('dropoff')
        for stamp in (11.,11.1,11.2):self.feed(t,stamp,'dropoff','blue','ring-blue')
        self.assertFalse(t.confirmed)
        for stamp in (12.,12.1,12.2):self.feed(t,stamp,'dropoff','red','ring-red')
        self.assertEqual(t.mode(12.2),'APPROACHING')
        self.assertEqual(t.target_id,'ring-red')

    def test_standoff_goal_respects_rotated_lane_and_relative_distance(self):
        lane=Corridor(2.,3.,math.pi/2,3.5,.2,.5)
        goal=visual.approach_goal((1.85,5.), (2.,3.,math.pi/2),lane,self.cfg,'pickup')
        self.assertIsNotNone(goal)
        self.assertLessEqual(abs(lane.project(goal.x,goal.y)[1]),.08+1e-8)
        for _ in range(3):
            next_goal=visual.approach_goal((1.85,5.),(goal.x,goal.y,goal.yaw),lane,self.cfg,'pickup')
            if next_goal is None:break
            goal=next_goal
        self.assertLess(math.hypot(goal.x-1.85,goal.y-5.),self.cfg.pickup_distance)
        self.assertAlmostEqual(goal.yaw,math.pi/2)
        self.assertIsNone(visual.approach_goal((0.,8.),(2.,3.,math.pi/2),lane,self.cfg,'pickup'))

    def test_goal_never_reverses_or_advances_past_a_near_target(self):
        lane=Corridor(0,0,0,3.5,.2,.5)
        self.assertIsNone(visual.approach_goal((.2,0),(0,0,0),lane,self.cfg,'pickup'))
        self.assertIsNone(visual.approach_goal((4.5,0),(0,0,0),lane,self.cfg,'pickup'))
        goal=visual.approach_goal((.48,0),(0,0,0),lane,self.cfg,'pickup')
        self.assertGreater(goal.x,0)
        self.assertLess(goal.x,.48)

    def test_nav2_tolerance_cannot_finish_outside_visual_stopping_window(self):
        base,controller=vendor()
        params=build_corridor_parameters(base,controller,self.cfg,'/tmp/tree.xml')
        cp=params['controller_server']['ros__parameters']
        self.assertLess(cp['general_goal_checker']['xy_goal_tolerance'],self.cfg.approach_stop_margin)
        self.assertLess(cp['FollowPath']['xy_goal_tolerance'],self.cfg.approach_stop_margin)
        self.assertLess(params['planner_server']['ros__parameters']['GridBased']['tolerance'],self.cfg.approach_stop_margin)

    def test_distant_target_uses_short_goals_that_fit_the_navigation_timeout(self):
        cfg=Settings.from_dict(dict(visual_targets_required=True,robot_length=.3,robot_width=.2,
            half_width=.2,clearance_margin=.02,goal_step=.3,min_advance=.08,max_linear=.03))
        goal=visual.approach_goal((3.,0),(0,0,0),Corridor(0,0,0,3.5,.2,.5),cfg,'dropoff')
        self.assertLessEqual(math.hypot(goal.x,goal.y),cfg.goal_step+1e-8)

    def test_goal_tolerance_covers_a_five_centimeter_dwb_grid_cell(self):
        # DWB GoalDist scores cells, so poses in its zero-score goal cell
        # can still differ by almost one cell diagonal in metric position.
        base,controller=vendor()
        base['local_costmap']['local_costmap']['ros__parameters']['resolution']=.05
        params=build_corridor_parameters(base,controller,self.cfg,'/tmp/tree.xml')
        tolerance=params['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']
        self.assertGreaterEqual(tolerance,math.sqrt(2)*.05)
        self.assertLess(tolerance,self.cfg.approach_stop_margin)

    def test_goal_cell_plateau_is_inside_visual_arrival_envelope(self):
        lane=Corridor(0,0,0,3.5,.2,.5)
        for operation in ('pickup','dropoff'):
            goal=visual.approach_goal((1.,0.),(.4,0.,0.),lane,self.cfg,operation)
            threshold=self.cfg.pickup_distance if operation=='pickup' else self.cfg.dropoff_distance
            # Conservative corner offset for the 5cm local costmap. This
            # is a discretization bound, not a simulated Nav2 controller.
            distance=math.hypot(1.-(goal.x-.05),goal.y-.05)
            self.assertLess(distance,threshold)


if __name__=='__main__':unittest.main()
