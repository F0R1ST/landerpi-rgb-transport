import math
import unittest

from corridor.grid import Grid, Corridor, choose_goal, mask_corridor


def room(obstacles=(), unknown=(), yaw=0.0):
    data = [0] * (60 * 40)
    for x, y in obstacles:
        data[y * 60 + x] = 100
    for x, y in unknown:
        data[y * 60 + x] = -1
    return Grid(60, 40, 0.1, -1.0, -2.0, yaw, tuple(data))


class GridTests(unittest.TestCase):
    def test_empty_lane_advances_in_start_direction(self):
        grid = room()
        lane = Corridor(0, 0, 0, 4.0, 1.0, 0.5)
        goal = choose_goal(grid, lane, (0, 0), radius=0.2, step=0.8)
        self.assertIsNotNone(goal)
        self.assertGreater(goal.x, 0.5)
        self.assertLessEqual(goal.x, 0.85)
        self.assertLess(abs(goal.y), 0.2)

    def test_box_can_be_bypassed_but_not_crossed(self):
        box = [(x, y) for x in range(15, 19) for y in range(17, 23)]
        grid = room(box)
        lane = Corridor(0, 0, 0, 4, 1.0, 0.5)
        goal = choose_goal(grid, lane, (0, 0), radius=0.15, step=1.4)
        self.assertGreater(goal.x, 0.9)
        self.assertTrue(any(abs(y) > 0.45 for x, y in goal.path))
        self.assertTrue(all(not (0.5 <= x < 0.9 and -0.3 <= y < 0.3)
                            for x, y in goal.path))

    def test_full_width_wall_and_unknown_front_are_not_crossed(self):
        wall = [(15, y) for y in range(40)]
        grid = room(wall)
        lane = Corridor(0, 0, 0, 4, 1.0, 0.5)
        goal = choose_goal(grid, lane, (0, 0), radius=0.2, step=1.0)
        if goal:
            self.assertLess(goal.x, 0.3)
        unknown = [(x, y) for x in range(14, 60) for y in range(40)]
        goal = choose_goal(room(unknown=unknown), lane, (0, 0), radius=0.2, step=1.0)
        if goal:
            self.assertLess(goal.x, 0.2)

    def test_mask_and_goal_respect_rotated_corridor(self):
        lane = Corridor(0, 0, math.pi / 2, 1.5, 0.6, 0.5)
        masked = mask_corridor(room(), lane)
        self.assertEqual(masked.value_at(0.9, 0.0), 100)
        self.assertEqual(masked.value_at(0.0, 0.8), 0)
        goal = choose_goal(room(), lane, (0, 0), radius=0.15, step=0.8)
        self.assertGreater(goal.y, 0.5)
        self.assertLess(abs(goal.x), 0.2)

    def test_grid_rotated_origin_roundtrip_and_no_diagonal_corner_cut(self):
        grid = Grid(3, 3, 1.0, 4, 5, math.pi / 2,
                    (0, 100, 0, 100, 0, 0, 0, 0, 0))
        x, y = grid.world(1, 0)
        self.assertAlmostEqual(x, 3.5)
        self.assertAlmostEqual(y, 6.5)
        self.assertEqual(grid.cell(x, y), (1, 0))
        lane = Corridor(3.5, 5.5, math.pi / 2, 5, 5, 5)
        self.assertIsNone(choose_goal(grid, lane, (3.5, 5.5), radius=0,
                                      step=4, min_advance=0.2))

    def test_robot_footprint_cannot_fit_narrow_gap(self):
        wall = [(15, y) for y in range(40) if y not in (19, 20)]
        goal = choose_goal(room(wall), Corridor(0, 0, 0, 4, 1, 0.5),
                           (0, 0), radius=0.2, step=1.4)
        if goal:
            self.assertLess(goal.x, 0.5)

    def test_revisited_lateral_goals_do_not_oscillate_forever(self):
        grid = room([(15, y) for y in range(40)])
        lane = Corridor(0, 0, 0, 4, 1, 0.5)
        goal = choose_goal(grid, lane, (0, 0), radius=0.2, step=1,
                           visited=[(0.05, y / 10) for y in range(-10, 11)])
        self.assertIsNone(goal)

    def test_invalid_grid_is_rejected(self):
        with self.assertRaises(ValueError):
            Grid(3, 3, 0.1, 0, 0, 0, (0,))

    def test_navigation_map_makes_unknown_and_uncertain_cells_lethal(self):
        raw = Grid(4, 1, 0.1, 0, 0, 0, (0, -1, 40, 100))
        private = mask_corridor(raw, Corridor(0, 0, 0, 2, 1, 1))
        self.assertEqual(private.data, (0, 100, 100, 100))
        self.assertEqual(raw.data, (0, -1, 40, 100))


if __name__ == '__main__':
    unittest.main()
