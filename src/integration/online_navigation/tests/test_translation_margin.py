"""Offline geometry cases for the reduced primary-detour grid allowance."""
import math
import unittest
from dataclasses import replace

from corridor.grid import Grid, Goal
from corridor.straight_route import obstructed, translation_path


class TranslationMarginTests(unittest.TestCase):
    footprint = (.372, .2)

    def grid(self, occupied, yaw=0.):
        grid = Grid(61, 61, .05, -1.525, -1.525, 0., (0,) * (61 * 61))
        values = list(grid.data)
        for x, y in occupied:
            col, row = grid.cell(x, y)
            values[row * grid.width + col] = 100
        # Rotate both the map and route, retaining identical cell geometry.
        c, s = math.cos(yaw), math.sin(yaw)
        return replace(grid, origin_x=c * grid.origin_x - s * grid.origin_y,
                       origin_y=s * grid.origin_x + c * grid.origin_y,
                       origin_yaw=yaw, data=tuple(values))

    def assert_route_clear(self, grid, pose, path):
        self.assertIsNotNone(path)
        self.assertEqual(path[0], pose[:2])
        for a, b in zip(path, path[1:]):
            self.assertFalse(obstructed(grid, (*a, pose[2]), Goal(*b, pose[2], ()),
                                        self.footprint))

    def test_free_start_near_rear_obstacle_can_plan_forward(self):
        for yaw in (0., math.pi / 6, math.pi / 4):
            with self.subTest(yaw=yaw):
                grid = self.grid(((-.25, 0.),), yaw)
                pose = (0., 0., yaw)
                goal = Goal(.8 * math.cos(yaw), .8 * math.sin(yaw), yaw, ())
                path = translation_path(grid, pose, goal, self.footprint)
                self.assert_route_clear(grid, pose, path)
                self.assertEqual(path[-1], (goal.x, goal.y))

    def test_lateral_route_fits_between_walls_45cm_apart(self):
        # Occupied squares at x=+/-25cm leave a 45cm physical gap.
        grid = self.grid(tuple((x, row * .05) for x in (-.25, .25)
                               for row in range(-30, 31)))
        pose = (0., 0., 0.)
        path = translation_path(grid, pose, Goal(0., .8, 0., ()), self.footprint)
        self.assert_route_clear(grid, pose, path)
        for x, _ in path:
            self.assertLess(abs(x) + .186, .225)

    def test_start_or_destination_overlapping_box_is_rejected(self):
        for obstacle in ((-.2, 0.), (.8, 0.)):
            with self.subTest(obstacle=obstacle):
                grid = self.grid((obstacle,))
                self.assertIsNone(translation_path(grid, (0., 0., 0.),
                                                  Goal(.8, 0., 0., ()), self.footprint))

    def test_diagonal_box_detour_keeps_all_segments_clear(self):
        for yaw, relative_heading in ((0., 0.), (math.pi / 6, .1),
                                      (math.pi / 4, -.2), (0., math.pi / 4)):
            with self.subTest(yaw=yaw, relative_heading=relative_heading):
                grid = self.grid(tuple((x * .05, y * .05) for x in range(8, 13)
                                       for y in range(-2, 3)), yaw)
                goal = Goal(.9 * math.cos(yaw), .9 * math.sin(yaw), yaw, ())
                pose = (0., 0., yaw + relative_heading)
                path = translation_path(grid, pose, goal, self.footprint)
                self.assert_route_clear(grid, pose, path)
                self.assertTrue(any(abs(-math.sin(yaw) * x + math.cos(yaw) * y) > .2
                                    for x, y in path))

    def test_off_center_connectors_and_diagonal_segments_stay_clear(self):
        grid = self.grid(tuple((x * .05, y * .05) for x in range(8, 13)
                               for y in range(-2, 3)))
        for dx, dy in ((-.024, .023), (.024, -.023), (0., 0.)):
            for heading in (0., .1, math.pi / 4):
                with self.subTest(dx=dx, dy=dy, heading=heading):
                    pose = (dx, dy, heading)
                    goal = Goal(.9 - dx, -dy, heading, ())
                    path = translation_path(grid, pose, goal, self.footprint)
                    self.assert_route_clear(grid, pose, path)
                    self.assertEqual(path[-1], (goal.x, goal.y))

    def test_wall_across_map_still_has_no_route(self):
        grid = self.grid(tuple((.4, row * .05) for row in range(-30, 31)))
        self.assertIsNone(translation_path(grid, (0., 0., 0.),
                                          Goal(.8, 0., 0., ()), self.footprint))


if __name__ == '__main__':
    unittest.main()
