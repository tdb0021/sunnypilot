"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest
from types import SimpleNamespace

from opendbc.car.chrysler.values import CAR, CarControllerParams
from openpilot.sunnypilot.selfdrive.controls.lib.no_lead_buffer import (
  NO_LEAD_BUFFER, NO_LEAD_COAST_ACCEL, NO_LEAD_HARD_ACCEL, NO_LEAD_OVERSPEED_ACCEL, NO_LEAD_RAMP,
  is_ram_hd_long, limit_no_lead_decel, no_lead_min_accel,
)

V_CRUISE = 29.0  # 65 mph


def lim(a, v_ego, lead=False, **kw):
  return limit_no_lead_decel(a, v_ego, V_CRUISE, lead, **kw)


class TestNoLeadBuffer(unittest.TestCase):
  def test_constants_fit_the_controller_thresholds(self):
    p = CarControllerParams
    self.assertAlmostEqual(NO_LEAD_BUFFER, 1.34, places=2)  # 3 mph
    # Inside the buffer the planner never asks for a friction brake, and a brake held from above the
    # buffer releases (the request is above the controller's exit threshold).
    self.assertGreater(NO_LEAD_COAST_ACCEL, p.BRAKE_EXIT_ACCEL)
    # Above the buffer the gentle floor is just past the friction threshold, and above a real stop.
    self.assertLess(NO_LEAD_OVERSPEED_ACCEL, p.BRAKE_ENTER_ACCEL)
    self.assertGreater(NO_LEAD_OVERSPEED_ACCEL, NO_LEAD_HARD_ACCEL)

  def test_no_braking_inside_the_buffer(self):
    for v_ego in (20.0, 29.0, 29.0 + NO_LEAD_BUFFER - 0.01):
      for a in (-0.3, -0.5, -0.9, -1.4):
        self.assertEqual(lim(a, v_ego), NO_LEAD_COAST_ACCEL, (v_ego, a))
      # Requests above the coast level, and positive ones, pass through.
      for a in (-0.2, -0.25, 0.0, 0.7):
        self.assertEqual(lim(a, v_ego), a)

  def test_gentle_braking_ramps_in_above_the_buffer(self):
    edge = V_CRUISE + NO_LEAD_BUFFER
    self.assertEqual(no_lead_min_accel(edge, V_CRUISE), NO_LEAD_COAST_ACCEL)
    self.assertAlmostEqual(no_lead_min_accel(edge + NO_LEAD_RAMP / 2, V_CRUISE), (NO_LEAD_COAST_ACCEL + NO_LEAD_OVERSPEED_ACCEL) / 2)
    self.assertEqual(no_lead_min_accel(edge + NO_LEAD_RAMP, V_CRUISE), NO_LEAD_OVERSPEED_ACCEL)
    self.assertEqual(no_lead_min_accel(edge + 5.0, V_CRUISE), NO_LEAD_OVERSPEED_ACCEL)  # capped at -0.8
    # A -1.2 request 4 mph over the set speed is limited to -0.8, never harder.
    self.assertEqual(lim(-1.2, edge + 2.0), NO_LEAD_OVERSPEED_ACCEL)
    # Monotonic and continuous across the buffer edge.
    vs = [edge - 0.5 + 0.05 * i for i in range(60)]
    floors = [no_lead_min_accel(v, V_CRUISE) for v in vs]
    self.assertTrue(all(b <= a + 1e-12 for a, b in zip(floors, floors[1:], strict=False)))
    self.assertTrue(all(abs(b - a) < 0.06 for a, b in zip(floors, floors[1:], strict=False)))

  def test_lead_present_is_normal(self):
    for v_ego in (20.0, 29.0, 35.0):
      for a in (-0.3, -1.0, -3.0):
        self.assertEqual(lim(a, v_ego, lead=True), a)

  def test_stops_hazards_and_hard_requests_are_not_softened(self):
    self.assertEqual(lim(-2.5, 29.0), -2.5)
    self.assertEqual(lim(NO_LEAD_HARD_ACCEL, 29.0), NO_LEAD_HARD_ACCEL)
    self.assertEqual(lim(-1.0, 29.0, should_stop=True), -1.0)
    self.assertEqual(lim(-1.0, 29.0, force_decel=True), -1.0)
    self.assertEqual(lim(-1.0, 29.0, fcw=True), -1.0)

  def test_only_ram_hd_with_openpilot_long_is_gated_in(self):
    def cp(brand, fingerprint, long):
      return SimpleNamespace(brand=brand, carFingerprint=fingerprint, openpilotLongitudinalControl=long)
    self.assertTrue(is_ram_hd_long(cp("chrysler", CAR.RAM_HD_5TH_GEN, True)))
    self.assertFalse(is_ram_hd_long(cp("chrysler", CAR.RAM_HD_5TH_GEN, False)))
    self.assertFalse(is_ram_hd_long(cp("chrysler", CAR.RAM_1500_5TH_GEN, True)))
    self.assertFalse(is_ram_hd_long(cp("chrysler", CAR.CHRYSLER_PACIFICA_2018, True)))
    self.assertFalse(is_ram_hd_long(cp("toyota", "TOYOTA_RAV4", True)))


if __name__ == "__main__":
  unittest.main()
