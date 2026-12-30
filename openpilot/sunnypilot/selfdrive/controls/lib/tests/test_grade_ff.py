"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import unittest
from types import SimpleNamespace

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.grade_ff import (
  DEADBAND_DEG, DT_DEFAULT, FF_CAP, FF_RATE, G, MIN_SPEED, GradeFF, close_lead_gate,
  ram_hd_grade_ff_enabled, set_speed_fade, uphill_grade_accel,
)
from openpilot.selfdrive.controls.lib.longcontrol import LongControl

DT = DT_DEFAULT
LIMITS = (-3.5, 2.0)
LEARN_KW = dict(a_ego=0.0, brake_pressed=False, steering_angle_deg=0.0)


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
    g = GradeFF()
    _settle(g, math.radians(4.0), n=800)
    self.assertGreater(g.a, 0.2)
    for _ in range(400):
      g.update(math.radians(-4.0), active=True, gas_pressed=False, v_ego=25.0,
               standstill=False, pose_valid=True)
    self.assertLess(g.a, 0.05)

  def test_deadband_1deg(self):
    self.assertEqual(DEADBAND_DEG, 1.0)
    below = math.radians(0.9)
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
      self.assertGreaterEqual(a, prev - 1e-15)
      prev = a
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


class TestGradeFFOffsetAndGates(unittest.TestCase):
  def test_offset_learning_converges_and_ff_stays_zero(self):
    g = GradeFF()
    pitch = math.radians(0.9)
    a = _settle(g, pitch, n=500, v_ego=25.0, **LEARN_KW)
    self.assertAlmostEqual(g.offset_deg, 0.9, places=3)
    self.assertEqual(a, 0.0)
    self.assertGreater(g.learned_time, 1.0)

  def test_learning_gated_by_conditions(self):
    pitch = math.radians(0.9)
    cases = [
      dict(a_ego=0.5, brake_pressed=False, steering_angle_deg=0.0, v_ego=25.0, gas_pressed=False),
      dict(a_ego=0.0, brake_pressed=False, steering_angle_deg=0.0, v_ego=10.0, gas_pressed=False),
      dict(a_ego=0.0, brake_pressed=True, steering_angle_deg=0.0, v_ego=25.0, gas_pressed=False),
      dict(a_ego=0.0, brake_pressed=False, steering_angle_deg=0.0, v_ego=25.0, gas_pressed=True),
      dict(a_ego=0.0, brake_pressed=False, steering_angle_deg=15.0, v_ego=25.0, gas_pressed=False),
    ]
    for kw in cases:
      g = GradeFF()
      gas = kw.pop("gas_pressed")
      v_ego = kw.pop("v_ego")
      for _ in range(300):
        g.update(pitch, active=True, gas_pressed=gas, v_ego=v_ego, standstill=False,
                 pose_valid=True, **kw)
      self.assertEqual(g.offset_deg, 0.0, kw)
      self.assertEqual(g.learned_time, 0.0, kw)

  def test_offset_not_reset_on_disengage(self):
    g = GradeFF()
    pitch = math.radians(0.9)
    _settle(g, pitch, n=200, **LEARN_KW)
    self.assertAlmostEqual(g.offset_deg, 0.9, places=3)
    learned = g.learned_time
    for _ in range(200):
      g.update(pitch, active=False, gas_pressed=False, v_ego=25.0, standstill=False,
               pose_valid=True, disengage=True, **LEARN_KW)
    self.assertAlmostEqual(g.offset_deg, 0.9, places=3)
    self.assertGreater(g.learned_time, learned)
    self.assertEqual(g.pitch_filter.x, 0.0)

  def test_lead_gate_ramps_ff_to_zero(self):
    g = GradeFF()
    pitch = math.radians(4.0)
    _settle(g, pitch)
    self.assertGreater(g.a, 0.3)
    self.assertTrue(close_lead_gate(True, 20.0, 25.0))
    self.assertFalse(close_lead_gate(True, 120.0, 25.0))
    prev = g.a
    a = g.update(pitch, active=True, gas_pressed=False, v_ego=25.0, standstill=False,
                 pose_valid=True, lead_gate=True)
    self.assertGreater(a, 0.0)
    self.assertLess(a, prev)
    _settle(g, pitch, n=400, lead_gate=True)
    self.assertAlmostEqual(g.a, 0.0, places=6)
    self.assertEqual(g.last_gate, "lead")

  def test_set_speed_fade(self):
    v_cruise = 30.0
    self.assertAlmostEqual(set_speed_fade(v_cruise - CV.MPH_TO_MS, v_cruise), 1.0, places=6)
    self.assertAlmostEqual(set_speed_fade(v_cruise, v_cruise), 0.0, places=6)
    self.assertAlmostEqual(set_speed_fade(v_cruise + 1.0, v_cruise), 0.0, places=6)
    mid = set_speed_fade(v_cruise - 0.5 * CV.MPH_TO_MS, v_cruise)
    self.assertAlmostEqual(mid, 0.5, places=5)

    g = GradeFF()
    pitch = math.radians(4.0)
    a_full = _settle(g, pitch, v_ego=25.0, v_cruise=30.0)
    self.assertGreater(a_full, 0.3)
    g2 = GradeFF()
    a_fade = _settle(g2, pitch, v_ego=30.0, v_cruise=30.0)
    self.assertAlmostEqual(a_fade, 0.0, places=6)

  def test_stale_radar_ramps_ff_to_zero(self):
    g = GradeFF()
    pitch = math.radians(4.0)
    _settle(g, pitch)
    self.assertGreater(g.a, 0.3)
    prev = g.a
    a = g.update(pitch, active=True, gas_pressed=False, v_ego=25.0, standstill=False,
                 pose_valid=True, radar_ok=False)
    self.assertGreater(a, 0.0)
    self.assertLess(a, prev)
    _settle(g, pitch, n=400, radar_ok=False)
    self.assertAlmostEqual(g.a, 0.0, places=6)
    self.assertEqual(g.last_gate, "radar_stale")


class TestGradeFFLongControl(unittest.TestCase):
  def _cp(self, fingerprint="RAM_HD_5TH_GEN", brand="chrysler", long=True):
    return SimpleNamespace(brand=brand, carFingerprint=fingerprint, openpilotLongitudinalControl=long,
                           longitudinalTuning=SimpleNamespace(kiBP=[0.], kiV=[0.3]), stopAccel=-2.0)

  def _cs(self, a_ego=0.0, v_ego=25.0, gas=False, steer=0.0):
    return SimpleNamespace(aEgo=a_ego, vEgo=v_ego, brakePressed=False, gasPressed=gas,
                           standstill=False, steeringAngleDeg=steer,
                           cruiseState=SimpleNamespace(standstill=False), vCruise=108.0)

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
    # Steer off-center so the 3 deg climb is not learned away as a flat-road offset.
    for _ in range(1200):
      out = loc.update(True, self._cs(a_ego=0.0, steer=20.0), 0.0, False, LIMITS, pitch=pitch, pose_valid=True,
                       v_cruise=30.0)
    self.assertGreater(loc.last_grade_ff, 0.4)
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
    out = None
    for _ in range(1200):
      out = loc.update(True, self._cs(a_ego=0.0, steer=20.0), LIMITS[1], False, LIMITS,
                       pitch=math.radians(8.0), pose_valid=True, v_cruise=30.0)
    self.assertLessEqual(out, LIMITS[1] + 1e-12)
    self.assertGreaterEqual(out, LIMITS[0] - 1e-12)

  def test_gas_and_disengage_ramp_longcontrol_ff(self):
    loc = self._loc()
    pitch = math.radians(4.0)
    for _ in range(1200):
      loc.update(True, self._cs(a_ego=0.0, steer=20.0), 0.0, False, LIMITS, pitch=pitch, pose_valid=True, v_cruise=30.0)
    held = loc.last_grade_ff
    self.assertGreater(held, 0.3)
    loc.update(True, self._cs(a_ego=0.0, gas=True, steer=20.0), 0.0, False, LIMITS, pitch=pitch, pose_valid=True, v_cruise=30.0)
    self.assertGreater(loc.last_grade_ff, 0.0)
    self.assertLess(loc.last_grade_ff, held)

    loc = self._loc()
    for _ in range(1200):
      loc.update(True, self._cs(a_ego=0.0, steer=20.0), 0.0, False, LIMITS, pitch=pitch, pose_valid=True, v_cruise=30.0)
    held = loc.last_grade_ff
    offset_before = loc.grade_ff.offset_deg
    loc.update(False, self._cs(a_ego=0.0, steer=20.0), 0.0, False, LIMITS, pitch=pitch, pose_valid=True, v_cruise=30.0)
    self.assertGreater(loc.last_grade_ff, 0.0)
    self.assertLess(loc.last_grade_ff, held)
    self.assertEqual(loc.grade_ff.pitch_filter.x, 0.0)
    self.assertEqual(loc.grade_ff.offset_deg, offset_before)

  def test_longcontrol_lead_and_stale_radar(self):
    loc = self._loc()
    pitch = math.radians(4.0)
    for _ in range(1200):
      loc.update(True, self._cs(a_ego=0.0, steer=20.0), 0.0, False, LIMITS, pitch=pitch, pose_valid=True, v_cruise=30.0)
    self.assertGreater(loc.last_grade_ff, 0.3)
    loc.update(True, self._cs(a_ego=0.0, steer=20.0), 0.0, False, LIMITS, pitch=pitch, pose_valid=True,
               v_cruise=30.0, lead_gate=True)
    self.assertGreater(loc.last_grade_ff, 0.0)
    for _ in range(400):
      loc.update(True, self._cs(a_ego=0.0, steer=20.0), 0.0, False, LIMITS, pitch=pitch, pose_valid=True,
                 v_cruise=30.0, radar_ok=False)
    self.assertAlmostEqual(loc.last_grade_ff, 0.0, places=6)


if __name__ == "__main__":
  unittest.main()
