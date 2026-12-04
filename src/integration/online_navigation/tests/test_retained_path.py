import math
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import xml.etree.ElementTree as ET
from corridor.grid import Grid
from corridor.settings import Settings
from corridor.path_validity import valid_remaining_path
from test_visual_navigation import load_coordinator


class RetainedPathTests(unittest.TestCase):
    def grid(self, changes=(), yaw=0):
        g=Grid(80,80,.025,-1,-1,yaw,(0,)*6400)
        data=list(g.data)
        for x,y,value in changes:
            col,row=g.cell(x,y);data[row*g.width+col]=value
        return replace(g,data=tuple(data))

    def test_retains_clear_route_despite_heading_change(self):
        for angle in (0,-.4,-.8):
            self.assertTrue(valid_remaining_path(self.grid(),[(0,0,0),(.7,0,0)],(0,0,angle),(.34,.24)))

    def test_side_obstacle_and_unknown_invalidate_even_if_center_is_free(self):
        for value in (100,-1):
            self.assertFalse(valid_remaining_path(self.grid([(.4,.10,value)]),
                [(0,0,0),(.7,0,0)],(0,0,0),(.34,.24)))

    def test_passed_obstacle_does_not_discard_remaining_clear_route(self):
        self.assertTrue(valid_remaining_path(self.grid([(-.1,0,100)]),
            [(0,0,0),(.4,0,0),(.7,0,0)],(.4,0,0),(.34,.24)))

    def test_rotation_sweep_checks_corners(self):
        g=self.grid([(.2,.15,100)])
        for angle in (0,math.pi/2):
            self.assertTrue(valid_remaining_path(g,[(0,0,angle)],(0,0,angle),(.5,.1)))
        self.assertFalse(valid_remaining_path(g,[(0,0,math.pi/2)],(0,0,0),(.5,.1)))

    def test_forward_motion_away_from_unknown_rear_is_not_a_swept_collision(self):
        g=self.grid([(-.19,0,-1)])
        self.assertTrue(valid_remaining_path(g,[(0,0,0),(.7,0,0)],(0,0,0),(.34,.24)))
        self.assertFalse(valid_remaining_path(g,[(-.1,0,0)],(0,0,0),(.34,.24)))

    def test_outside_map_disconnected_empty_and_nonfinite_are_invalid(self):
        for path,pose in (([],(0,0,0)), ([(0,0,0)],(.4,0,0)),
                ([(0,0,0),(1,0,0)],(0,0,0)), ([(math.nan,0,0)],(0,0,0))):
            self.assertFalse(valid_remaining_path(self.grid(),path,pose,(.34,.24)))

    def test_rotated_map_and_low_inflation_costs_are_supported(self):
        g=replace(self.grid(yaw=.2),data=(60,)*6400)
        self.assertTrue(valid_remaining_path(g,[(0,0,0),(.5,0,0)],(0,0,0),(.34,.24)))

    def test_inscribed_cost_is_not_inflated_over_body_twice(self):
        path=[(0,0,0),(.7,0,0)]
        self.assertTrue(valid_remaining_path(self.grid([(.4,.10,99)]),path,(0,0,0),(.34,.24)))
        self.assertFalse(valid_remaining_path(self.grid([(.4,0,99)]),path,(0,0,0),(.34,.24)))

    def test_opt_in_requires_matching_pose_planner_and_cruise(self):
        self.assertFalse(Settings().retain_valid_path)
        for value in (True,'true'):
            with self.assertRaises(ValueError):Settings.from_dict({'retain_valid_path':value})

    def test_service_rejects_stale_map_wrong_frame_and_unavailable_tf(self):
        m=load_coordinator();m.yaw=lambda q:0
        n=m.CorridorNode.__new__(m.CorridorNode)
        n.cfg=Settings(robot_length=.3,robot_width=.2,clearance_margin=.02)
        n.costmap=self.grid();n.costmap_at=10
        n.pose=lambda:(0,0,0);n.get_logger=lambda:NS(debug=lambda s:None)
        req=NS(path=NS(header=NS(frame_id='map'),poses=[NS(header=NS(frame_id='map'),
            pose=NS(position=NS(x=x,y=0),orientation=None)) for x in (0,.5)]))
        with patch.object(m.time,'monotonic',return_value=10):
            self.assertTrue(n.path_valid(req,NS(is_valid=False)).is_valid)
            req.path.header.frame_id='odom'
            self.assertFalse(n.path_valid(req,NS(is_valid=True)).is_valid)
            req.path.header.frame_id='map'
            n.pose=lambda:(_ for _ in ()).throw(Exception('TF unavailable'))
            self.assertFalse(n.path_valid(req,NS(is_valid=True)).is_valid)
        with patch.object(m.time,'monotonic',return_value=20):
            self.assertFalse(n.path_valid(req,NS(is_valid=True)).is_valid)

    def test_replan_is_fallback_after_goal_and_body_validation(self):
        tree=ET.parse(Path(__file__).parents[1]/'corridor_cruise_stable.xml')
        fallback=tree.find('.//RateController/Fallback')
        self.assertEqual([p.tag for p in fallback],['ReactiveSequence','ComputePathToPose'])
        self.assertEqual(fallback[0].find('Inverter')[0].tag,'GlobalUpdatedGoal')
        self.assertEqual(fallback[0][1].tag,'IsPathValid')
        self.assertEqual(tree.find('.//FollowPath').attrib['controller_id'],'CruisePath')
