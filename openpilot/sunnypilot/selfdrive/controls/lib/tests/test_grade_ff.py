"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import unittest
from types import SimpleNamespace

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.grade_ff import (
  DEADBAND_DEG, DT_DEFAULT, FF_CAP, FF_RATE, G, MIN_SPEED, GradeFF, ram_hd_grade_ff_enabled,
  uphill_grade_accel,
)
from openpilot.selfdrive.controls.lib.longcontrol import LongControl

DT = DT_DEFAULT
LIMITS = (-3.5, 2.0)


def _settle(grade: GradeFF, pitch_rad: float, n: int = 1200, **kw):
  defaults = dict(active=True, gas_pressed=False, v_ego=25.0, standstill=False, pose_valid=True)
  defaults.update(kw)
  a = 0.0
  for _ in range(n):
    a = grade.update(pitch_rad, **defaults)
  return a


class TestGradeFFShaping(unittest.TestCase):
  def test_uphill_positive_and_capped(self):
    # 3 deg climb: g*sin(3°) ~= 0.513, under the 0.8 cap, and must be positive.
    pitch = math.radians(3.0)
    expected = G * math.sin(pitch)
    self.assertGreater(expected, 0.4)
    self.assertLess(expected, FF_CAP)
    a = _settle(GradeFF(), pitch)
    self.assertGreater(a, 0.0)
    self.assertAlmostEqual(a, expected, places=2)

    # 10 deg would be g*sin(10°) ~= 1.70; cap at 0.8.
    a_cap = _settle(GradeFF(), math.radians(10.0))
    self.assertAlmostEqual(a_cap, FF_CAP, places=3)
    self.assertLessEqual(a_cap, FF_CAP + 1e-12)
    self.assertAlmostEqual(uphill_grade_accel(math.radians(10.0)), FF_CAP, places=6)

  def test_downhill_is_zero(self):
    a = _settle(GradeFF(), math.radians(-4.0))
    self.assertEqual(a, 0.0)
    self.assertEqual(uphill_grade_accel(math.radians(-4.0)), 0.0)
    # Never add extra braking: a downhill sample after an uphill ramp still targets 0.
    g = GradeFF()
    _settle(g, math.radians(4.0), n=800)
    self.assertGreater(g.a, 0.2)
    for _ in range(400):
      g.update(math.radians(-4.0), active=True, gas_pressed=False, v_ego=25.0,
               standstill=False, pose_valid=True)
    self.assertLess(g.a, 0.05)

  def test_deadband(self):
    below = math.radians(DEADBAND_DEG - 0.15)
    above = math.radians(DEADBAND_DEG + 0.4)
    self.assertEqual(uphill_grade_accel(below), 0.0)
    self.assertGreater(uphill_grade_accel(above), 0.0)
    self.assertEqual(_settle(GradeFF(), below), 0.0)
    self.assertGreater(_settle(GradeFF(), above), 0.05)

  def test_rate_limit(self):
    g = GradeFF()
    pitch = math.radians(8.0)
    prev = 0.0
    max_step = FF_RATE * DT + 1e-12
    for _ in range(800):
      a = g.update(pitch, active=True, gas_pressed=False, v_ego=25.0,
                   standstill=False, pose_valid=True)
      self.assertLessEqual(a - prev, max_step)
      self.assertGreaterEqual(a, prev - 1e-15)  # climbing in, never a step down
      prev = a
    # 0.8 m/s^2 at 0.5 m/s^3 needs at least 1.6 s; after 0.4 s we must still be well below the cap.
    g2 = GradeFF()
    a_early = _settle(g2, pitch, n=40)
    self.assertLessEqual(a_early, FF_RATE * 40 * DT + 1e-9)
    self.assertLess(a_early, FF_CAP)

  def test_gas_press_ramps_to_zero(self):
    g = GradeFF()
    _settle(g, math.radians(4.0))
    self.assertGreater(g.a, 0.3)
    prev = g.a
    max_step = FF_RATE * DT + 1e-12
    # First gas sample must ease down, not step to 0.
    a = g.update(math.radians(4.0), active=True, gas_pressed=True, v_ego=25.0,
                 standstill=False, pose_valid=True)
    self.assertGreater(a, 0.0)
    self.assertLessEqual(prev - a, max_step)
    for _ in range(400):
      prev = g.a
      a = g.update(math.radians(4.0), active=True, gas_pressed=True, v_ego=25.0,
                   standstill=False, pose_valid=True)
      self.assertLessEqual(prev - a, max_step)
    self.assertAlmostEqual(g.a, 0.0, places=6)

  def test_disengage_ramps_to_zero_and_resets_filter(self):
    g = GradeFF()
    _settle(g, math.radians(4.0))
    self.assertGreater(g.a, 0.3)
    self.assertGreater(g.pitch_filter.x, 0.0)
    prev = g.a
    a = g.update(math.radians(4.0), active=False, gas_pressed=False, v_ego=25.0,
                 standstill=False, pose_valid=True, disengage=True)
    self.assertGreater(a, 0.0)
    self.assertLess(a, prev)
    self.assertEqual(g.pitch_filter.x, 0.0)
    max_step = FF_RATE * DT + 1e-12
    for _ in range(400):
      prev = g.a
      a = g.update(math.radians(4.0), active=False, gas_pressed=False, v_ego=25.0,
                   standstill=False, pose_valid=True, disengage=True)
      self.assertLessEqual(prev - a, max_step)
    self.assertAlmostEqual(g.a, 0.0, places=6)

  def test_low_speed_and_invalid_pose_ramp_to_zero(self):
    g = GradeFF()
    _settle(g, math.radians(4.0))
    held = g.a
    a = g.update(math.radians(4.0), active=True, gas_pressed=False, v_ego=MIN_SPEED - 0.1,
                 standstill=False, pose_valid=True)
    self.assertLess(a, held)
    self.assertGreater(a, 0.0)
    _settle(g, math.radians(4.0), n=400, v_ego=MIN_SPEED - 0.1)
    self.assertAlmostEqual(g.a, 0.0, places=6)

    g = GradeFF()
    _settle(g, math.radians(4.0))
    held = g.a
    a = g.update(math.radians(4.0), active=True, gas_pressed=False, v_ego=25.0,
                 standstill=False, pose_valid=False)
    self.assertLess(a, held)
    _settle(g, math.radians(4.0), n=400, pose_valid=False)
    self.assertAlmostEqual(g.a, 0.0, places=6)


class TestGradeFFLongControl(unittest.TestCase):
  def _cp(self, fingerprint="RAM_HD_5TH_GEN", brand="chrysler", long=True):
    return SimpleNamespace(brand=brand, carFingerprint=fingerprint, openpilotLongitudinalControl=long,
                           longitudinalTuning=SimpleNamespace(kiBP=[0.], kiV=[0.3]), stopAccel=-2.0)

  def _cs(self, a_ego=0.0, v_ego=25.0, gas=False):
    return SimpleNamespace(aEgo=a_ego, vEgo=v_ego, brakePressed=False, gasPressed=gas,
                           standstill=False, cruiseState=SimpleNamespace(standstill=False))

  def _loc(self, **cp_kw):
    loc = LongControl(self._cp(**cp_kw), custom.CarParamsSP.new_message())
    loc.update(True, self._cs(), 0.0, False, LIMITS)
    loc.pid.i = 0.0
    return loc

  def test_scope_ram_hd_openpilot_long_only(self):
    self.assertTrue(ram_hd_grade_ff_enabled(self._cp()))
    self.assertFalse(ram_hd_grade_ff_enabled(self._cp(long=False)))
    self.assertFalse(ram_hd_grade_ff_enabled(self._cp(fingerprint="RAM_1500_5TH_GEN")))
    self.assertFalse(ram_hd_grade_ff_enabled(self._cp(brand="toyota", fingerprint="TOYOTA_RAV4")))

  def test_uphill_feedforward_added_before_clip_and_in_pid_f(self):
    loc = self._loc()
    pitch = math.radians(3.0)
    out = None
    for _ in range(1200):
      out = loc.update(True, self._cs(a_ego=0.0), 0.0, False, LIMITS, pitch=pitch, pose_valid=True)
    self.assertGreater(loc.last_grade_ff, 0.4)
    # PID feedforward is plan (0) + grade, so anti-windup sees the total.
    self.assertAlmostEqual(loc.pid.f, loc.last_grade_ff, places=6)
    self.assertAlmostEqual(out, loc.pid.p + loc.pid.i + loc.pid.d + loc.pid.f, places=5)
    self.assertGreater(out, 0.4)
    self.assertLessEqual(out, LIMITS[1])

  def test_downhill_does_not_change_output(self):
    loc_flat = self._loc()
    loc_down = self._loc()
    pitch = math.radians(-4.0)
    out_flat = out_down = None
    for _ in range(400):
      out_flat = loc_flat.update(True, self._cs(a_ego=-0.1), -0.1, False, LIMITS)
      out_down = loc_down.update(True, self._cs(a_ego=-0.1), -0.1, False, LIMITS,
                                 pitch=pitch, pose_valid=True)
    self.assertEqual(loc_down.last_grade_ff, 0.0)
    self.assertAlmostEqual(out_flat, out_down, places=6)

  def test_other_car_ignores_pitch(self):
    loc = self._loc(fingerprint="RAM_1500_5TH_GEN")
    out = None
    for _ in range(400):
      out = loc.update(True, self._cs(), 0.0, False, LIMITS, pitch=math.radians(5.0), pose_valid=True)
    self.assertEqual(loc.last_grade_ff, 0.0)
    self.assertAlmostEqual(out, 0.0, places=6)

  def test_output_stays_inside_accel_limits(self):
    loc = self._loc()
    # Plan already at the cap; grade must not push the clipped output past pos_limit.
    out = None
    for _ in range(1200):
      out = loc.update(True, self._cs(a_ego=0.0), LIMITS[1], False, LIMITS,
                       pitch=math.radians(8.0), pose_valid=True)
    self.assertLessEqual(out, LIMITS[1] + 1e-12)
    self.assertGreaterEqual(out, LIMITS[0] - 1e-12)

  def test_gas_and_disengage_ramp_longcontrol_ff(self):
    loc = self._loc()
    pitch = math.radians(4.0)
    for _ in range(1200):
      loc.update(True, self._cs(), 0.0, False, LIMITS, pitch=pitch, pose_valid=True)
    held = loc.last_grade_ff
    self.assertGreater(held, 0.3)
    loc.update(True, self._cs(gas=True), 0.0, False, LIMITS, pitch=pitch, pose_valid=True)
    self.assertGreater(loc.last_grade_ff, 0.0)
    self.assertLess(loc.last_grade_ff, held)

    loc = self._loc()
    for _ in range(1200):
      loc.update(True, self._cs(), 0.0, False, LIMITS, pitch=pitch, pose_valid=True)
    held = loc.last_grade_ff
    loc.update(False, self._cs(), 0.0, False, LIMITS, pitch=pitch, pose_valid=True)
    self.assertGreater(loc.last_grade_ff, 0.0)
    self.assertLess(loc.last_grade_ff, held)
    self.assertEqual(loc.grade_ff.pitch_filter.x, 0.0)


if __name__ == "__main__":
  unittest.main()
