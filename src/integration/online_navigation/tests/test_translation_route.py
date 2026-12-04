import math,unittest
import numpy as np
from types import SimpleNamespace as NS
from corridor.grid import Grid,Goal
from corridor.footprint_clearance import footprint_cells
from corridor.straight_route import obstructed,translation_path
from corridor.straight_navigation import StraightNavigation
from corridor.settings import Settings
from dataclasses import replace
import test_visual_navigation as visual_fixture

class TranslationRouteTests(unittest.TestCase):
    def grid(self):
        w,h,res=100,80,.02;values=[]
        for row in range(h):
            for col in range(w):
                x=-.4+(col+.5)*res;y=-.8+(row+.5)*res
                values.append(100 if .45<x<.75 and -.14<y<.14 else 0)
        return Grid(w,h,res,-.4,-.8,0.,tuple(values))

    def test_box_detour_is_translation_and_keeps_forward_destination(self):
        grid=self.grid();pose=(0.,0.,0.);goal=Goal(1.1,0.,0.,())
        self.assertTrue(obstructed(grid,pose,goal,(.3,.2)))
        path=translation_path(grid,pose,goal,(.3,.2))
        self.assertIsNotNone(path);self.assertGreater(max(abs(p[1]) for p in path),.24)
        self.assertEqual(path[-1],(1.1,0.))
        state=[0.,0.,0.];commands=[]
        nav=StraightNavigation(Settings(straight_visual=True,robot_length=.3,robot_width=.2),
                               lambda:tuple(state),lambda:(True,0.),lambda x,y,w:commands.append((x,y,w)))
        nav.route=path;nav.kind='search'
        request=NS(pose=NS(pose=NS(position=NS(x=goal.x,y=goal.y),orientation=NS(z=0.,w=1.))))
        nav.send(request,0.)
        for tick in range(1800):
            nav.tick(tick*.1);x,y,w=commands[-1]
            self.assertEqual(w,0.)
            state[0]+=x*.1;state[1]+=y*.1
            for col,row in footprint_cells(grid,state,(.3,.2)):
                self.assertNotEqual(grid.data[row*grid.width+col],100)
            if nav.idle:break
        self.assertTrue(nav.idle);self.assertGreater(state[0],1.)

    def test_clear_or_unknown_ahead_does_not_require_route_confirmation(self):
        grid=self.grid();grid=Grid(grid.width,grid.height,grid.resolution,grid.origin_x,grid.origin_y,0.,(-1,)*len(grid.data))
        self.assertFalse(obstructed(grid,(0.,0.,0.),Goal(.8,0.,0.,()),(.3,.2)))

    def test_impassable_box_is_not_a_route_through_the_box(self):
        g=self.grid();values=list(g.data)
        for row in range(g.height):
            for col in range(g.width):
                x,y=g.world(col,row)
                if .45<x<.75:values[row*g.width+col]=100
        g=Grid(g.width,g.height,g.resolution,g.origin_x,g.origin_y,0.,tuple(values))
        self.assertIsNone(translation_path(g,(0.,0.,0.),Goal(1.1,0.,0.,()),(.3,.2)))

    def test_coordinator_replans_while_mecanum_translates_around_box(self):
        fixture=visual_fixture.VisualCoordinatorTests();fixture.setUp();n=fixture.n
        n.cfg=replace(n.cfg,straight_visual=True,approach_goal_tolerance=.01,approach_stop_margin=.03,
                      clearance_margin=0.,enforce_corridor_width=False)
        n.mission.cfg=n.cfg
        n.lane=replace(n.lane,enforce_width=False)
        n.grid=self.grid();position=[0.,0.,0.];commands=[]
        n.pose=lambda:tuple(position);n.health=lambda now:(tuple(position),'')
        n.nav=StraightNavigation(n.cfg,n.pose,lambda:(True,0.),lambda *v:commands.append(v))
        n.last_goal=None
        for tick in range(1600):
            fixture.tick(1.+tick*.05)
            x,y,w=commands[-1];self.assertEqual(w,0.)
            position[0]+=x*.05;position[1]+=y*.05
            for col,row in footprint_cells(n.grid,position,n.cfg.planning_footprint):
                if 0<=col<n.grid.width and 0<=row<n.grid.height:
                    self.assertNotEqual(n.grid.data[row*n.grid.width+col],100)
            if position[0]>1.15:break
        self.assertGreater(position[0],1.15)
        self.assertTrue(any(abs(v[1])>.01 for v in commands))

    def test_visual_approach_can_use_observed_detour_before_map_reaches_target(self):
        fixture=visual_fixture.VisualCoordinatorTests();fixture.setUp();n=fixture.n
        n.cfg=replace(n.cfg,straight_visual=True,enforce_corridor_width=False)
        n.lane=replace(n.lane,enforce_width=False)
        g=self.grid();width=80  # map ends at x=1.2; target at x=1.3 is not yet mapped
        n.grid=Grid(width,g.height,g.resolution,g.origin_x,g.origin_y,0.,
                    tuple(g.data[row*g.width+col] for row in range(g.height) for col in range(width)))
        goal=n.straight_goal((0.,0.,0.),Goal(1.3,0.,0.,()),True)
        self.assertIsNotNone(goal)
        self.assertTrue(goal.path)
        self.assertGreater(max(abs(p[1]) for p in goal.path),.24)
        nav=StraightNavigation(n.cfg,lambda:(0.,0.,0.),lambda:(True,0.),lambda *v:None)
        nav.kind='approach';nav.route=goal.path
        nav.send(NS(pose=NS(pose=NS(position=NS(x=goal.x,y=goal.y),orientation=NS(z=0.,w=1.)))),0.)
        commands=[];nav.publish=lambda *v:commands.append(v);nav.tick(.1)
        self.assertLessEqual(math.hypot(*commands[-1][:2]),min(n.cfg.max_linear,.10)+1e-12)
        self.assertEqual(commands[-1][2],0.)

class RetainedTranslationRouteTests(unittest.TestCase):
    def setup_route(self,occupied=((0.,.15),(.4,0.))):
        self.fixture=visual_fixture.VisualCoordinatorTests();self.fixture.setUp()
        n=self.fixture.n
        n.cfg=replace(n.cfg,straight_visual=True,robot_length=.372,robot_width=.2,
                      clearance_margin=0.,enforce_corridor_width=False,max_linear=.15,
                      approach_goal_tolerance=.01,no_goal_timeout=0.)
        n.mission.cfg=n.cfg;n.lane=replace(n.lane,enforce_width=False)
        self.position=[0.,0.,0.];self.sample=0.;self.commands=[]
        n.pose=lambda:tuple(self.position);n.health=lambda now:(n.pose(),'')
        n.nav=StraightNavigation(n.cfg,n.pose,lambda:(True,self.sample),
                                lambda *v:self.commands.append(v))
        self.n=n;self.set_obstacles(occupied)
        self.original=Goal(.8,0.,0.,((0.,0.),(0.,-.3),(.8,-.3),(.8,0.)))
        n.last_goal=self.original;n.last_goal_kind='search';n.nav.route=self.original.path
        n.nav.send(NS(pose=NS(pose=NS(position=NS(x=.8,y=0.),orientation=NS(z=0.,w=1.)))),0.)
        return n

    def set_obstacles(self,occupied):
        g=Grid(61,61,.05,-1.525,-1.525,0.,(0,)*(61*61));data=list(g.data)
        for x,y in occupied:
            col,row=g.cell(x,y);data[row*g.width+col]=100
        self.n.grid=replace(g,data=tuple(data))

    def tick(self,now):
        self.sample=now;self.fixture.tick(now)

    def test_clear_detour_continues_when_padded_replanning_cannot_start(self):
        n=self.setup_route()
        self.assertIsNone(translation_path(n.grid,n.pose(),Goal(.8,0.,0.,()),n.cfg.planning_footprint))
        self.tick(1.)
        self.assertTrue(n.nav.active)
        self.assertIs(n.last_goal,self.original)
        self.assertLess(self.commands[-1][1],0.)

    def test_repeated_refresh_finishes_detour_without_crossing_occupied_cells(self):
        n=self.setup_route();reached=False
        for i in range(500):
            self.tick(1.+i*.05)
            x,y,w=self.commands[-1]
            self.assertEqual(w,0.);self.assertLessEqual(math.hypot(x,y),.15+1e-10)
            self.position[0]+=x*.05;self.position[1]+=y*.05
            self.assertFalse(obstructed(n.grid,n.pose(),Goal(*self.position[:2],0.,()),n.cfg.planning_footprint))
            if math.hypot(self.position[0]-.8,self.position[1])<.01:
                reached=True;break
        self.assertTrue(reached,'A valid existing detour must make progress through rolling updates')

    def test_obstacle_on_consumed_segment_does_not_restart_or_reject_remaining_route(self):
        n=self.setup_route()
        self.position[:]=[0.,-.3,0.];n.nav.tick(.1)  # Consume the first corner.
        self.position[:]=[.2,-.3,0.]
        self.set_obstacles(((0.,-.15),(.4,0.)))  # Behind the driven part of the route.
        self.tick(1.);self.tick(1.1)
        self.assertIs(n.last_goal,self.original)
        self.assertGreater(self.commands[-1][0],0.)
        np.testing.assert_allclose(self.commands[-1][1:],(0.,0.),atol=1e-12)

    def test_new_obstacle_on_later_segment_replans_instead_of_retaining_route(self):
        n=self.setup_route(occupied=((.4,0.),(.4,-.3)))
        self.tick(1.)
        self.assertTrue(n.nav.active);self.assertIsNot(n.last_goal,self.original)
        self.assertTrue(n.last_goal.path)
        points=(n.pose()[:2],)+n.last_goal.path[1:]
        for a,b in zip(points,points[1:]):
            self.assertFalse(obstructed(n.grid,(*a,0.),Goal(*b,0.,()),n.cfg.planning_footprint))

    def test_obstacle_on_connector_to_next_corner_uses_existing_cancellation(self):
        n=self.setup_route(occupied=((0.,.15),(.4,0.),(0.,-.15)))
        self.tick(1.)
        self.assertEqual(n.nav.state,'CANCELING')
        self.assertEqual(self.commands[-1],(0.,0.,0.))
        self.assertEqual(n.mission.state,'TO_PICKUP')

    def test_blocked_route_with_no_alternative_recovers_after_map_changes(self):
        n=self.setup_route(occupied=((0.,.15),(.4,0.),(.4,-.3)))
        self.tick(1.);self.assertEqual(n.nav.state,'CANCELING')
        self.tick(1.1);self.tick(1.8)
        self.assertTrue(n.nav.idle)
        self.set_obstacles(((.4,0.),))
        self.tick(2.4)
        self.assertTrue(n.nav.active);self.assertIsNotNone(n.last_goal)
        self.assertEqual(n.mission.state,'TO_PICKUP')

    def test_visual_target_still_stops_an_active_detour(self):
        n=self.setup_route();self.fixture.confirm(start=1.,xy=(.6,0.))
        self.tick(1.2)
        self.assertEqual(n.nav.state,'CANCELING')
        self.assertEqual(self.commands[-1],(0.,0.,0.))
        self.assertFalse(n.permit_pub.publish.call_args.args[0]['enabled'])


class CornerMergeTests(unittest.TestCase):
    def test_grid_aligned_routes_keep_corners_reversals_and_first_driven_point(self):
        from corridor import straight_route
        self.assertTrue(callable(getattr(straight_route,'corner_path',None)))
        cases=[
            ([],[]), ([(0,0)],[0]), ([(0,0),(1,0)],[0,1]),
            ([(0,0),(1,0),(2,0),(3,0),(4,0)],[0,1,4]),
            ([(0,0),(1,0),(2,0),(2,1),(2,2),(3,2),(4,2)],[0,1,2,4,6]),
            ([(0,0),(1,0),(2,0),(3,0),(2,0),(1,0)],[0,1,3,5]),
            ([(0,0),(1,0),(1,1),(2,1),(2,2)],[0,1,2,3,4]),
            ([(0,0),(1,1),(2,2),(3,3)],[0,1,3]),
            ([(0,0),(1,0),(3,0),(5,0)],[0,1,3]),
            ([(0,0),(1,0),(1,0),(2,0),(3,0)],[0,1,2,4]),
        ]
        for yaw in (0.,math.pi/3,-1.459):
            grid=Grid(20,20,.05,2.31,-4.27,yaw,(0,)*400)
            for cells,indices in cases:
                with self.subTest(yaw=yaw,cells=cells):
                    path=tuple(grid.world(*cell) for cell in cells)
                    self.assertEqual(straight_route.corner_path(grid,path),tuple(path[i] for i in indices))

    def fallback_fixture(self):
        fixture=visual_fixture.VisualCoordinatorTests();fixture.setUp();n=fixture.n
        n.cfg=replace(n.cfg,straight_visual=True,enforce_corridor_width=False,max_linear=.15,
                      clearance_margin=0.,approach_goal_tolerance=.01)
        n.lane=replace(n.lane,enforce_width=False)
        grid=TranslationRouteTests().grid();width=80
        n.grid=Grid(width,grid.height,grid.resolution,grid.origin_x,grid.origin_y,0.,
                    tuple(grid.data[r*grid.width+c] for r in range(grid.height) for c in range(width)))
        return n

    def test_real_fallback_keeps_initial_connector_and_reduces_straight_line_braking(self):
        from corridor.grid import choose_costmap_goal
        n=self.fallback_fixture();position=[.003,.004,0.]
        raw=choose_costmap_goal(n.grid,n.lane,position[:2],n.cfg.goal_step,n.cfg.min_advance,
                               math.hypot(*n.cfg.planning_footprint)/2,
                               footprint=n.cfg.planning_footprint,heading=0.)
        merged=n.straight_goal(tuple(position),Goal(1.3,0.,0.,()),False)
        self.assertIsNotNone(raw);self.assertIsNotNone(merged)
        self.assertLess(len(merged.path),len(raw.path))
        self.assertEqual(merged.path[:2],raw.path[:2])
        self.assertEqual(merged.path[-1],raw.path[-1])
        self.assertAlmostEqual(sum(math.dist(a,b) for a,b in zip(raw.path,raw.path[1:])),
                               sum(math.dist(a,b) for a,b in zip(merged.path,merged.path[1:])))
        commands=[]
        nav=StraightNavigation(n.cfg,lambda:tuple(position),lambda:(True,0.),lambda *v:commands.append(v))
        nav.route=merged.path
        request=NS(pose=NS(pose=NS(position=NS(x=merged.x,y=merged.y),orientation=NS(z=0.,w=1.))))
        nav.send(request,0.)
        position[:2]=raw.path[1];nav.tick(.1)
        self.assertAlmostEqual(math.hypot(*commands[-1][:2]),.15)
        position[:]=[.003,.004,0.];nav.replace(request,.15)
        for i in range(1200):
            nav.tick(.2+i*.05);x,y,w=commands[-1]
            self.assertEqual(w,0.);self.assertLessEqual(math.hypot(x,y),.15+1e-10)
            position[0]+=x*.05;position[1]+=y*.05
            self.assertFalse(obstructed(n.grid,tuple(position),Goal(*position[:2],0.,()),n.cfg.planning_footprint))
            if nav.idle:break
        self.assertTrue(nav.idle)
        self.assertEqual(nav.take_result(),'SUCCEEDED')


if __name__=='__main__':unittest.main()
