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
  NO_LEAD_PI_FLOOR, NO_LEAD_OVS_BRAKE_HOLD, NO_LEAD_OVS_PI_MIN, NO_LEAD_OVS_REF_V, NO_LEAD_SLEW,
  IRRELEVANT_LEAD_ENTER_S, IRRELEVANT_LEAD_GAP_S,
  IrrelevantLeadGate, buffer_gas_windup_ok, in_no_lead_buffer, in_no_lead_overspeed, irrelevant_lead_now,
  is_ram_hd_long, no_lead_buffer_integrator, no_lead_overspeed_ref, limit_no_lead_decel, no_lead_min_accel,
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

  def test_floor_is_for_plain_cruise_only(self):
    # STE-15: a model/e2e decel is not floored (red light, route 31 9:20:52: -1.4 at 4.3 mph became -0.25 and the
    # truck rolled), a plain-cruise decel with no lead still is.
    v_low = 4.3 * 0.44704
    v_40 = 40 * 0.44704
    # 1. cruise source, no lead, -0.4: floored to coast level
    self.assertEqual(lim(-0.4, 20.0, plan_cruise=True), NO_LEAD_COAST_ACCEL)
    self.assertEqual(lim(-0.4, 20.0), NO_LEAD_COAST_ACCEL)  # default is cruise
    # 2. e2e/model source, -1.4 at 4.3 mph: passes through
    self.assertEqual(lim(-1.4, v_low, plan_cruise=False), -1.4)
    # 3. e2e source, -1.2 at about 40 mph: passes through
    self.assertEqual(lim(-1.2, v_40, plan_cruise=False), -1.2)
    # mild model decels pass too (3 s of -0.34..-0.70 was hidden before)
    for a in (-0.3, -0.5, -0.7, -1.0):
      self.assertEqual(lim(a, 20.0, plan_cruise=False), a)
    # cruise source still ramps in gently above the buffer
    self.assertEqual(lim(-1.2, V_CRUISE + NO_LEAD_BUFFER + 2.0, plan_cruise=True), NO_LEAD_OVERSPEED_ACCEL)

  def test_planner_passes_plan_source_and_is_gated(self):
    from openpilot.cereal import log
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
    src = log.LongitudinalPlan.LongitudinalPlanSource

    def sm(lead=False):
      lead_msg = SimpleNamespace(present=lead)
      return {'radarState': SimpleNamespace(leadOne=lead_msg, leadTwo=SimpleNamespace(present=False)),
              'controlsState': SimpleNamespace(forceDecel=False)}

    def plan(ram_hd, source):
      p = LongitudinalPlannerSP.__new__(LongitudinalPlannerSP)  # only the fields limit_no_lead_decel reads
      p.no_lead_buffer = ram_hd
      p.mpc = SimpleNamespace(source=source)
      return p
    # Ram HD: cruise source floored, e2e source passes, lead source with a real lead passes
    self.assertEqual(plan(True, src.cruise).limit_no_lead_decel(sm(), -0.4, 20.0, V_CRUISE, False, False), NO_LEAD_COAST_ACCEL)
    self.assertEqual(plan(True, src.e2e).limit_no_lead_decel(sm(), -1.4, 1.9, V_CRUISE, False, False), -1.4)
    self.assertEqual(plan(True, src.e2e).limit_no_lead_decel(sm(), -1.2, 17.9, V_CRUISE, False, False), -1.2)
    self.assertEqual(plan(True, src.lead0).limit_no_lead_decel(sm(lead=True), -0.4, 20.0, V_CRUISE, False, False), -0.4)
    # other cars: untouched whatever the source
    for s in (src.cruise, src.e2e):
      self.assertEqual(plan(False, s).limit_no_lead_decel(sm(), -0.4, 20.0, V_CRUISE, False, False), -0.4)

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

  def test_in_no_lead_buffer_within_3_mph_either_side_any_plan_source(self):
    def buf(v_ego, lead=False, cruise=True, sp_cruise=True, stop=False):
      return in_no_lead_buffer(v_ego, V_CRUISE, lead, cruise, sp_cruise, stop)
    # within 3 mph over or under: on target
    for over in (-NO_LEAD_BUFFER, -1.0, -0.2, 0.0, 0.01, 0.7, NO_LEAD_BUFFER):
      self.assertTrue(buf(V_CRUISE + over), over)
    # outside the buffer: normal speed control
    for over in (-NO_LEAD_BUFFER - 0.01, -3.0, NO_LEAD_BUFFER + 0.01, 3.0):
      self.assertFalse(buf(V_CRUISE + over), over)
    # plan source (cruise or model/e2e) no longer matters: with no lead e2e is the min most of the time
    v = V_CRUISE + 0.5
    self.assertTrue(buf(v, cruise=False))
    self.assertTrue(buf(V_CRUISE - 0.5, cruise=False))
    # leadOne, a curve/map/speed-limit target, or a planned stop: normal
    self.assertFalse(buf(v, lead=True))
    self.assertFalse(buf(v, sp_cruise=False))
    self.assertFalse(buf(v, stop=True))

  def test_lead_two_alone_keeps_the_buffer_lead_one_turns_it_off(self):
    # controlsd passes leadOne and not the irrelevant-lead gate. leadTwo is not part of that gate.
    from pathlib import Path
    text = (Path(__file__).resolve().parents[5] / "selfdrive/controls/controlsd.py").read_text()
    self.assertIn("has_lead = lead.present and not self.irrelevant_lead", text)
    self.assertNotIn("leadTwo.present", text)
    v = V_CRUISE + 0.5
    self.assertTrue(in_no_lead_buffer(v, V_CRUISE, False, True, True, False))
    self.assertFalse(in_no_lead_buffer(v, V_CRUISE, True, True, True, False))

  def test_gas_windup_only_under_the_set_speed(self):
    # unchanged from before the buffer fix: under the set speed (hills, headwind) the PI may still wind up gas;
    # at or over the set speed it never does
    self.assertTrue(buffer_gas_windup_ok(V_CRUISE - 0.5, V_CRUISE))
    self.assertTrue(buffer_gas_windup_ok(V_CRUISE, V_CRUISE))
    self.assertFalse(buffer_gas_windup_ok(V_CRUISE + 0.01, V_CRUISE))
    self.assertFalse(buffer_gas_windup_ok(V_CRUISE + 1.0, V_CRUISE))

  def test_pi_floor_is_closed_throttle_and_short_of_the_brake(self):
    from opendbc.car.chrysler.carcontroller import torque_base, torque_gain
    p = CarControllerParams
    self.assertGreater(NO_LEAD_PI_FLOOR, p.BRAKE_ENTER_ACCEL + 0.15)
    for v in (15.0, 20.0, 25.0, 29.0, 33.0, 36.0):
      self.assertLessEqual(torque_base(v) + torque_gain(v) * NO_LEAD_PI_FLOOR, p.DRAG_WINDOW_FLOOR, v)

  def test_buffer_integrator(self):
    f = no_lead_buffer_integrator
    # gas side: no wind-up from zero or above, unwind of a decel integrator stops at zero
    self.assertEqual(f(0.3, 0.31, -0.1), 0.3)
    self.assertEqual(f(0.0, 0.01, -0.1), 0.0)
    self.assertEqual(f(-0.3, -0.29, -0.1), -0.29)
    self.assertEqual(f(-0.001, 0.002, -0.1), 0.0)
    # under the set speed gas may wind up when allowed (NO_LEAD_UNDER_GAS_WINDUP), decel clamp still applies
    self.assertEqual(f(0.3, 0.31, 0.1, gas_windup_ok=True), 0.31)
    self.assertEqual(f(-0.7, -0.69, 0.1, gas_windup_ok=True), -0.6)
    # decel side: unwinds gas and winds decel down so that integrator + plan >= the floor
    self.assertEqual(f(0.3, 0.29, -0.15), 0.29)
    self.assertAlmostEqual(f(-0.3, -0.36, -0.15), NO_LEAD_PI_FLOOR + 0.15)
    self.assertAlmostEqual(f(-0.2, -0.2, -0.15), -0.2)
    # an integrator already below the floor is pulled back up to it, not held (7:41 CT route 47: I -0.65, plan -0.2)
    self.assertAlmostEqual(f(-0.65, -0.651, -0.2), NO_LEAD_PI_FLOOR + 0.2)
    self.assertAlmostEqual(f(-0.65, -0.60, 0.1), NO_LEAD_PI_FLOOR - 0.1)
    for a_t in (0.5, 0.1, -0.1, -0.3, -0.49):
      for i_prev in (-1.5, -0.8, -0.4, 0.0, 0.4):
        for step in (-0.01, 0.0, 0.01):
          self.assertGreaterEqual(a_t + f(i_prev, i_prev + step, a_t), NO_LEAD_PI_FLOOR - 1e-9)
    # a planner request at or below the floor: the integrator may still unwind gas to zero, decel is not pulled
    self.assertEqual(f(0.3, 0.29, -1.5), 0.29)
    self.assertEqual(f(0.001, -0.002, -1.5), 0.0)
    self.assertEqual(f(-0.14, -0.15, -1.2), -0.14)


class TestIrrelevantLead(unittest.TestCase):
  # 55 mph, 80 m ahead is a 3.2 s gap. +0.4 mph is the route 5a overspeed that was dragging.
  V = 55.2 * 0.44704
  D = 80.0

  def test_raw_conditions(self):
    self.assertTrue(irrelevant_lead_now(True, self.D, self.V, 0.0, 0.0, True))
    self.assertFalse(irrelevant_lead_now(False, self.D, self.V, 0.0, 0.0, True))
    self.assertFalse(irrelevant_lead_now(True, self.D, self.V, 0.0, 0.0, False))  # plan source is a lead or e2e
    self.assertFalse(irrelevant_lead_now(True, self.V * IRRELEVANT_LEAD_GAP_S, self.V, 0.0, 0.0, True))  # gap == 2 s
    self.assertFalse(irrelevant_lead_now(True, self.D, self.V, 0.0, -0.3, True))  # braking
    self.assertFalse(irrelevant_lead_now(True, self.D, self.V, -0.5 - 1e-3, 0.0, True))  # closing

  def test_enters_after_one_second_and_drops_immediately(self):
    gate = IrrelevantLeadGate()
    dt = 0.01
    n_enter = int(IRRELEVANT_LEAD_ENTER_S / dt)
    for _ in range(n_enter - 1):
      self.assertFalse(gate.update(dt, True, self.D, self.V, 0.0, 0.0, True))
    self.assertTrue(gate.update(dt, True, self.D, self.V, 0.0, 0.0, True))
    # a lead plan, a brake, or closing drops it on that frame
    self.assertFalse(gate.update(dt, True, self.D, self.V, 0.0, 0.0, False))
    self.assertFalse(gate.active)
    for _ in range(n_enter):
      gate.update(dt, True, self.D, self.V, 0.0, 0.0, True)
    self.assertTrue(gate.active)
    self.assertFalse(gate.update(dt, True, self.D, self.V, 0.0, -0.4, True))
    for _ in range(n_enter):
      gate.update(dt, True, self.D, self.V, 0.2, 0.0, True)
    self.assertTrue(gate.active)
    self.assertFalse(gate.update(dt, True, self.D, self.V, -1.0, 0.0, True))


class TestNoLeadOverspeed(unittest.TestCase):
  def test_overspeed_gate(self):
    v = V_CRUISE + NO_LEAD_BUFFER + 0.5
    self.assertTrue(in_no_lead_overspeed(v, V_CRUISE, False, True, False, False, -0.2))
    self.assertFalse(in_no_lead_overspeed(v, V_CRUISE, True, True, False, False, -0.2))
    self.assertFalse(in_no_lead_overspeed(v, V_CRUISE, False, True, True, False, -0.2))
    self.assertFalse(in_no_lead_overspeed(v, V_CRUISE, False, True, False, True, -0.2))
    self.assertFalse(in_no_lead_overspeed(v, V_CRUISE, False, False, False, False, -0.2))
    self.assertFalse(in_no_lead_overspeed(v, V_CRUISE, False, True, False, False, NO_LEAD_HARD_ACCEL))
    self.assertFalse(in_no_lead_overspeed(V_CRUISE + NO_LEAD_BUFFER, V_CRUISE, False, True, False, False, -0.2))

  def test_overspeed_ref_values(self):
    self.assertEqual(NO_LEAD_OVS_REF_V, [-0.15, -0.25, -0.8])
    self.assertAlmostEqual(no_lead_overspeed_ref(V_CRUISE + NO_LEAD_BUFFER, V_CRUISE), -0.15)
    self.assertAlmostEqual(no_lead_overspeed_ref(V_CRUISE + NO_LEAD_BUFFER + 1.0, V_CRUISE), -0.25)
    self.assertAlmostEqual(no_lead_overspeed_ref(V_CRUISE + NO_LEAD_BUFFER + 3.0, V_CRUISE), -0.8)
    self.assertAlmostEqual(no_lead_overspeed_ref(V_CRUISE + NO_LEAD_BUFFER + 0.5, V_CRUISE), -0.20)

  def test_overspeed_integrator_never_winds_below_the_brake_floor(self):
    from openpilot.common.realtime import DT_CTRL
    from openpilot.selfdrive.controls.lib.longcontrol import LongControl
    from opendbc.car.chrysler.values import CarControllerParams
    cp = SimpleNamespace(longitudinalTuning=SimpleNamespace(kiBP=[0.], kiV=[0.3]), stopAccel=-2.0)
    cp_sp = SimpleNamespace(enableGasInterceptor=False)
    limits = (-3.5, 2.0)

    def loc():
      control = LongControl(cp, cp_sp)
      control.update(True, cs0, 0.0, False, limits)
      return control

    cs = SimpleNamespace(aEgo=0.4, vEgo=30.0, brakePressed=False, cruiseState=SimpleNamespace(standstill=False))
    cs0 = SimpleNamespace(aEgo=0.0, vEgo=30.0, brakePressed=False, cruiseState=SimpleNamespace(standstill=False))
    control = loc()
    ref = -0.25
    ff = max(-0.2, ref)
    i_min = min(0.0, NO_LEAD_OVS_PI_MIN - ff)
    for _ in range(4000):
      control.update(True, cs, -0.2, False, limits, False, False, ref, False)
      self.assertGreaterEqual(control.pid.i, i_min - 1e-9)
    self.assertAlmostEqual(control.pid.i, i_min, places=6)
    self.assertGreaterEqual(control.pid.i, NO_LEAD_OVS_PI_MIN - 1e-9)

    control = loc()
    control.last_output_accel = CarControllerParams.BRAKE_ENTER_ACCEL
    held = [control.update(True, cs0, -0.2, False, limits, False, False, -0.2, False) for _ in range(8)]
    self.assertTrue(all(abs(a - NO_LEAD_OVS_BRAKE_HOLD) < 1e-6 for a in held))
    back = control.update(True, cs0, -0.2, False, limits, True, False, None, True)
    self.assertAlmostEqual(back, CarControllerParams.BRAKE_EXIT_ACCEL, places=6)

    control = loc()
    first = control.update(True, cs0, 0.0, False, limits, True)
    jumped = control.update(True, cs0, -0.8, False, limits, False, False, -0.8, False)
    self.assertAlmostEqual(jumped, first - NO_LEAD_SLEW * DT_CTRL, places=6)


if __name__ == "__main__":
  unittest.main()

