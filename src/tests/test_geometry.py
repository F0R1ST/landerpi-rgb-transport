import copy
import unittest
import numpy as np
from robot.geometry import localize, quaternion_rotation


class GeometryTests(unittest.TestCase):
    def setUp(self):
        self.rgb = np.zeros((100, 100, 3), np.uint8)
        self.rgb[20:80, 20:80] = (200, 0, 0)
        self.depth = np.full((100, 100), 1200, np.uint16)
        self.depth[20:80, 20:80] = 400
        self.meta = dict(sync_delta_s=0, driver_parameters={'align_mode': True}, depth_unit_m=.001,
                         rgb_frame='camera', rgb_info={'k': [100., 0, 50, 0, 100., 50, 0, 0, 1.], 'd': [0]*5})
        self.box = dict(box_xyxy=[15, 15, 85, 85], label='blue cube', score=.8)

    def test_foreground_not_background(self):
        result = localize(self.rgb, self.depth, self.meta, self.box)
        self.assertTrue(result['localization_valid'])
        self.assertAlmostEqual(result['depth_m'], .4)
        np.testing.assert_allclose(result['point_camera_m'], [-.002, -.002, .4], atol=1e-9)
        self.assertFalse(result['grasp_ready'])

    def test_hole_does_not_fall_back_to_background(self):
        self.depth[20:80, 20:80] = 0
        result = localize(self.rgb, self.depth, self.meta, self.box)
        self.assertFalse(result['localization_valid'])
        self.assertNotIn('point_camera_m', result)

    def test_multiple_depth_surfaces_rejected(self):
        self.depth[20:50, 20:80] = 800
        self.assertFalse(localize(self.rgb, self.depth, self.meta, self.box)['localization_valid'])

    def test_no_alignment_or_unsynchronized_rejected(self):
        for key in ['alignment', 'time']:
            meta = copy.deepcopy(self.meta)
            if key == 'alignment':
                meta['driver_parameters'] = {}
            else:
                meta['sync_delta_s'] = .2
            self.assertFalse(localize(self.rgb, self.depth, meta, self.box)['localization_valid'])

    def test_wrong_color_is_not_localized(self):
        self.box['label'] = 'red cube'
        self.assertFalse(localize(self.rgb, self.depth, self.meta, self.box)['localization_valid'])

    def test_known_rigid_transform(self):
        self.meta['transforms'] = {'base_link<-camera': {'translation': [1, 2, 3],
                                                       'quaternion_xyzw': [0, 0, 0, 1]}}
        result = localize(self.rgb, self.depth, self.meta, self.box)
        np.testing.assert_allclose(result['point_base_link_diagnostic_m'], [.998, 1.998, 3.4], atol=1e-9)

    def test_known_rotation(self):
        np.testing.assert_allclose(quaternion_rotation([0, 0, np.sqrt(.5), np.sqrt(.5)])@[1, 0, 0],
                                   [0, 1, 0], atol=1e-12)


if __name__ == '__main__':
    unittest.main()
