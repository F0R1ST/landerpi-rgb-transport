"""Candidate screening may use a rectangle, without weakening Nav2 collision checks."""
import math
import unittest
from corridor.grid import Grid, Corridor, choose_costmap_goal
from corridor.settings import Settings
from configuration import build_corridor_parameters
from test_parameters import vendor


class RectangularRouteTests(unittest.TestCase):
    def channel(self, gap=.4, unknown=False):
        w,h=100,60;res=.025;ox,oy=-.5,-.75
        data=tuple((-1 if unknown else 100) if abs(oy+(y+.5)*res)>=gap/2 else 0
                   for y in range(h) for x in range(w))
        return Grid(w,h,res,ox,oy,0.,data)

    def choose(self, grid, heading=0., rectangle=True):
        return choose_costmap_goal(grid,Corridor(0,0,0,3,.2,.5,False),
            (0,0),.6,.1,math.hypot(.3,.2)/2+.02,stable=True,
            footprint=(.34,.24) if rectangle else None,
            heading=heading if rectangle else None)

    def test_aligned_body_can_pass_where_circumcircle_rejects(self):
        g=self.channel()
        self.assertIsNone(self.choose(g,rectangle=False))
        goal=self.choose(g)
        self.assertIsNotNone(goal)
        self.assertGreater(goal.x,.5)
        self.assertLess(abs(goal.y),.04)

    def test_too_narrow_or_crosswise_body_stays_blocked(self):
        self.assertIsNone(self.choose(self.channel(gap=.23)))
        self.assertIsNone(self.choose(self.channel(gap=.35),heading=math.pi/2))

    def test_unknown_center_route_is_not_opened(self):
        g=self.channel(unknown=True)
        data=tuple(-1 if .3<g.world(i%g.width,i//g.width)[0]<.65 else v
                   for i,v in enumerate(g.data))
        goal=self.choose(Grid(g.width,g.height,g.resolution,g.origin_x,g.origin_y,0,data))
        self.assertTrue(goal is None or goal.x<.3)

    def test_opt_in_requires_dimensions_and_preserves_nav2_checks(self):
        self.assertFalse(Settings().rectangular_route)
        for value in (True,'true'):
            with self.assertRaises(ValueError):Settings.from_dict({'rectangular_route':value})
        cfg=Settings.from_dict({'rectangular_route':True,'use_costmap_route':True,
            'robot_length':.3,'robot_width':.2,'clearance_margin':.02,'cruise_waypoints':True})
        base,controller=vendor()
        p=build_corridor_parameters(base,controller,cfg,'/test/tree.xml')
        for plugin in ('FollowPath','CruisePath'):
            self.assertIn('ObstacleFootprint',p['controller_server']['ros__parameters'][plugin]['critics'])
        for name in ('local_costmap','global_costmap'):
            self.assertEqual(p[name][name]['ros__parameters']['footprint_padding'],.02)
            self.assertTrue(p[name][name]['ros__parameters']['track_unknown_space'])
