import math
import unittest
from corridor import scan_geometry


class ScanGeometryTests(unittest.TestCase):
    def test_variable_input_counts_have_same_output_angles_and_near_hit(self):
        for n in (449,450,451,452,453,454):
            values=[2.]*n;values[0]=.4
            result=scan_geometry.fixed_ranges(values,0.,2*math.pi/n)
            self.assertEqual(len(result),360)
            self.assertAlmostEqual(result[180],.4)
            self.assertTrue(all(math.isfinite(x) for x in result))

    def test_no_returns_and_missing_sectors_never_become_clear_space(self):
        result=scan_geometry.fixed_ranges([float('nan')]*451,0.,2*math.pi/451)
        self.assertTrue(all(math.isnan(x) for x in result))
        partial=scan_geometry.fixed_ranges([.4,.3],0.,.001)
        self.assertEqual(partial[180],.3)
        self.assertTrue(math.isnan(partial[0]))

    def test_invalid_geometry_is_rejected(self):
        for step in (0.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):scan_geometry.fixed_ranges([1.],0.,step)
