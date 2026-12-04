import unittest
from robot.cargo_health import cargo_health

class CargoHealthTests(unittest.TestCase):
    def test_contact_temperature_and_hold_time_are_all_required(self):
        good={'joint2_temperature_c':30,'gripper_temperature_c':30,'gripper_position':350}
        self.assertTrue(cargo_health(good,10)['healthy'])
        for change in ({'joint2_temperature_c':46},{'gripper_temperature_c':48},{'gripper_position':150}):
            self.assertFalse(cargo_health({**good,**change},10)['healthy'])
        self.assertFalse(cargo_health(good,121)['healthy'])
        self.assertFalse(cargo_health({},10)['healthy'])
        self.assertFalse(cargo_health({**good,'gripper_position':float('nan')},10)['healthy'])
