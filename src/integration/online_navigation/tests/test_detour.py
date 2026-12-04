import math
import unittest
from corridor.grid import Grid, Corridor, choose_forward_candidate
from corridor import grid as planning


def field(yaw=0.,wall=False):
    c,s=math.cos(yaw),math.sin(yaw)
    data=[]
    for r in range(80):
        for col in range(140):
            x,y=-1+(col+.5)*.05,-2+(r+.5)*.05
            data.append(100 if .8<=x<=1.4 and (wall or abs(y)<.30) else 0)
    return Grid(140,80,.05,-c+2*s,-s-2*c,yaw,tuple(data))


class DetourTests(unittest.TestCase):
    def test_legacy_free_center_can_overlap_box(self):
        grid=field();lane=Corridor(0,0,0,5.,2.,.5,False)
        # A regression example: the old best point is free, but its front hits the box.
        old=choose_forward_candidate(grid,lane,(.4,0),.3,.08,.12)
        self.assertEqual(grid.value_at(old.x,old.y),0)
        self.assertEqual(grid.value_at(old.x+.16,old.y),100)
        new=planning.choose_costmap_goal(grid,lane,(.4,0),.6,.1,.20)
        self.assertIsNotNone(new)
        self.assertGreater(abs(new.y),.30)

    def test_route_bypasses_box_and_returns_to_initial_axis(self):
        for yaw in (0.,math.pi/2):
            grid=field(yaw);lane=Corridor(0,0,yaw,5.,2.,.5,False)
            position=(0.,0.);history=[];visited=[]
            for _ in range(30):
                goal=planning.choose_costmap_goal(grid,lane,position,.6,.1,.20,visited=visited)
                self.assertIsNotNone(goal)
                for x,y in goal.path:
                    a,l=lane.project(x,y)
                    self.assertFalse(.60<a<1.60 and abs(l)<.48,(a,l))
                position=(goal.x,goal.y);history.append(lane.project(*position))
                visited.append(position)
                if history[-1][0]>3.8:break
            self.assertGreater(history[-1][0],3.8)
            self.assertGreater(max(abs(y) for x,y in history),.45)
            self.assertLess(abs(history[-1][1]),.15)

    def test_wall_does_not_produce_a_goal_on_the_other_side(self):
        grid=field(wall=True);lane=Corridor(0,0,0,5.,2.,.5,False)
        goal=planning.choose_costmap_goal(grid,lane,(.4,0),.6,.1,.20)
        self.assertTrue(goal is None or goal.x<.60)

    def test_unknown_and_failed_waypoints_are_not_treated_as_free(self):
        grid=field();lane=Corridor(0,0,0,5.,2.,.5,False)
        first=planning.choose_costmap_goal(grid,lane,(.4,0),.6,.1,.20)
        second=planning.choose_costmap_goal(grid,lane,(.4,0),.6,.1,.20,
            failed=((first.x,first.y),))
        self.assertIsNotNone(second)
        self.assertGreater(math.hypot(second.x-first.x,second.y-first.y),.20)
        unknown=Grid(140,80,.05,-1,-2,0,(-1,)*11200)
        self.assertIsNone(planning.choose_costmap_goal(unknown,lane,(0,0),.6,.1,.20))

    def test_failure_near_current_pose_does_not_trap_the_start_cell(self):
        grid=field();lane=Corridor(0,0,0,5.,2.,.5,False)
        goal=planning.choose_costmap_goal(grid,lane,(.4,0),.6,.1,.20,failed=((.5,0),))
        self.assertIsNotNone(goal)
        self.assertGreater(math.hypot(goal.x-.5,goal.y),.22)
