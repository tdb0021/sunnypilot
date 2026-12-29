import unittest

from opendbc.car.chrysler.ram_hd_torque_test import BASE_LIMIT, CEILING, clamp_limit, map_normal_torque


class TestRamHdTorqueTestUiHelpers(unittest.TestCase):
  def test_base_and_ceiling(self):
    self.assertEqual(BASE_LIMIT, 361)
    self.assertEqual(CEILING, 450)
    self.assertEqual(clamp_limit(360), 361)
    self.assertEqual(clamp_limit(451), 450)

  def test_mapping_does_not_use_raised_limit(self):
    self.assertEqual(map_normal_torque(1.0), 361)
    self.assertNotEqual(map_normal_torque(1.0), 450)
