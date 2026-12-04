import copy
import unittest

from configuration import build_corridor_parameters
from corridor.settings import Settings


def vendor():
    base = {name: {'ros__parameters': {}} for name in (
        'controller_server', 'planner_server', 'smoother_server', 'behavior_server', 'bt_navigator')}
    for name in ('local_costmap', 'global_costmap'):
        base[name] = {name: {'ros__parameters': {
            'plugins': ['obstacle_layer', 'inflation_layer'],
            'static_layer': {}, 'obstacle_layer': {'scan': {'topic': 'wrong'}},
            'inflation_layer': {'inflation_radius': 0.1}}}}
    base['planner_server']['ros__parameters'] = {'GridBased': {'allow_unknown': True}}
    base['bt_navigator']['ros__parameters']['default_nav_through_poses_bt_xml'] = '/vendor/old.xml'
    controller = {'controller_server': {'ros__parameters': {
        'progress_checker': {}, 'general_goal_checker': {}, 'FollowPath': {}}}}
    return base, controller


class ParameterTests(unittest.TestCase):
    def test_private_map_constrains_both_costmaps_and_no_localization(self):
        base, controller = vendor()
        original = copy.deepcopy((base, controller))
        p = build_corridor_parameters(base, controller, Settings(), '/custom/tree.xml')
        self.assertEqual((base, controller), original)
        self.assertNotIn('amcl', p)
        self.assertNotIn('map_server', p)
        for name in ('local_costmap', 'global_costmap'):
            cp = p[name][name]['ros__parameters']
            self.assertEqual(cp['plugins'][0], 'static_layer')
            self.assertEqual(cp['static_layer']['map_topic'], '/corridor/navigation_map')
            self.assertGreaterEqual(cp['robot_radius'], 0.28 - 1e-9)
            self.assertEqual(cp['obstacle_layer']['scan']['topic'], '/scan_raw')
        ctrl = p['controller_server']['ros__parameters']
        self.assertEqual(ctrl['FollowPath']['max_vel_x'], 0.08)
        self.assertEqual(ctrl['FollowPath']['max_vel_y'], 0.0)
        self.assertLessEqual(ctrl['general_goal_checker']['xy_goal_tolerance'], 0.1)
        self.assertEqual(p['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'], '/custom/tree.xml')
        self.assertEqual(p['bt_navigator']['ros__parameters']['default_nav_through_poses_bt_xml'],
                         '/custom/corridor_through_poses.xml')


if __name__ == '__main__':
    unittest.main()
