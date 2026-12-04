import unittest
from robot_clock import clock_offset,request_fresh

class RobotClockTests(unittest.TestCase):
    def test_measured_offset_accepts_fresh_request_without_rewriting_source_stamp(self):
        offset=clock_offset(110.,110.2,100.1)
        self.assertAlmostEqual(offset,10.)
        self.assertTrue(request_fresh(100.15,110.3,offset))
        self.assertFalse(request_fresh(95.,110.3,offset))
        self.assertFalse(request_fresh(105.,110.3,offset))
    def test_unbounded_network_delay_or_clock_step_is_not_calibration(self):
        for before,after in ((100.,102.),(100.,99.)):
            with self.assertRaises(ValueError):clock_offset(before,after,90.)
