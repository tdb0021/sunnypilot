"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import os
import unittest
from pathlib import Path
from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.controls.lib.no_lead_buffer import (
  NO_LEAD_COAST_ACCEL, is_ram_hd_long, limit_no_lead_decel,
)
from openpilot.sunnypilot.selfdrive.controls.lib.ram_hd_gps_long import (
  COAST_ACCEL, COAST_END_M, COAST_MIN_SPEED_MS, GPS_JERK, GPS_STALE_S, MPH_TO_MS, SLOWDOWN_DECEL,
  GpsFix, RamHdGpsLong, decel_distance_m, load_spots, match_path, read_gps_fix,
  replay_drive, summarize_replay, valid_set_speed_ms,
)

SPOTS = load_spots()
S1 = next(s for s in SPOTS["slowdowns"] if s["id"] == 1)
L3 = next(s for s in SPOTS["lights"] if s["id"] == 3)
L12 = next(s for s in SPOTS["lights"] if s["id"] == 12)
L13 = next(s for s in SPOTS["lights"] if s["id"] == 13)
CSV_CANDIDATES = [
  os.environ.get("DEC29_DRIVE_CSV", ""),
  "/home/ubuntu/.cursor/projects/agent-repos-sunnypilot/uploads/dec29_drive_5327.csv",
]


def _fix_at(path_pt, bearing, speed_ms=20.0, **kw) -> GpsFix:
  lat, lon, _along = path_pt
  defaults = dict(latitude=lat, longitude=lon, bearing_deg=bearing, speed_ms=speed_ms,
                  has_fix=True, horizontal_accuracy=3.0, bearing_accuracy_deg=4.0, age_s=0.0,
                  source="gpsLocationExternal")
  defaults.update(kw)
  return GpsFix(**defaults)


def _point_along(feature, along_m):
  path = feature["path"]
  best = min(path, key=lambda p: abs(p[2] - along_m))
  return best


class TestMatchPath(unittest.TestCase):
  def test_on_path_same_direction(self):
    pt = _point_along(S1, -200)
    m = match_path(pt[0], pt[1], S1["approach_bearing_deg"], S1["path"])
    self.assertTrue(m.on_path)
    self.assertLess(m.cross_track_m, 5.0)
    self.assertAlmostEqual(m.along_m, -200, delta=30)

  def test_opposite_direction_rejected(self):
    pt = _point_along(S1, -200)
    m = match_path(pt[0], pt[1], (S1["approach_bearing_deg"] + 180) % 360, S1["path"])
    self.assertFalse(m.on_path)
    self.assertGreater(m.heading_err_deg, 150)

  def test_crossing_road_rejected(self):
    # 80 m north of the eastbound approach, heading north: crossing road.
    pt = _point_along(S1, -200)
    lat = pt[0] + 80.0 / 110540.0
    m = match_path(lat, pt[1], 0.0, S1["path"])
    self.assertFalse(m.on_path)

  def test_far_from_path_rejected(self):
    pt = _point_along(L3, -150)
    lon = pt[1] + 120.0 / (111320.0 * math.cos(math.radians(pt[0])))
    m = match_path(pt[0], lon, L3["approach_bearing_deg"], L3["path"])
    self.assertFalse(m.on_path)
    self.assertGreater(m.cross_track_m, 40.0)


class TestGpsValidity(unittest.TestCase):
  def test_missing_fix_unusable(self):
    fix = _fix_at(_point_along(S1, -100), S1["approach_bearing_deg"], has_fix=False)
    self.assertFalse(fix.usable)

  def test_stale_unusable(self):
    fix = _fix_at(_point_along(S1, -100), S1["approach_bearing_deg"], age_s=GPS_STALE_S + 0.1)
    self.assertFalse(fix.usable)

  def test_poor_accuracy_unusable(self):
    fix = _fix_at(_point_along(S1, -100), S1["approach_bearing_deg"], horizontal_accuracy=80.0)
    self.assertFalse(fix.usable)

  def test_prefers_gps_location_external(self):
    ext = SimpleNamespace(latitude=S1["lat"], longitude=S1["lon"], bearingDeg=89.0, speed=20.0,
                          hasFix=True, horizontalAccuracy=2.0, bearingAccuracyDeg=3.0)
    qcom = SimpleNamespace(latitude=0.0, longitude=0.0, bearingDeg=0.0, speed=0.0,
                           hasFix=False, horizontalAccuracy=0.0, bearingAccuracyDeg=180.0)
    sm = {"gpsLocationExternal": ext, "gpsLocation": qcom}
    fix = read_gps_fix(sm, now=10.0)
    self.assertEqual(fix.source, "gpsLocationExternal")
    self.assertTrue(fix.usable)

  def test_falls_back_to_gps_location(self):
    qcom = SimpleNamespace(latitude=S1["lat"], longitude=S1["lon"], bearingDeg=89.0, speed=20.0,
                           hasFix=True, horizontalAccuracy=4.0, bearingAccuracyDeg=5.0)
    sm = {"gpsLocation": qcom}
    fix = read_gps_fix(sm, now=10.0)
    self.assertEqual(fix.source, "gpsLocation")
    self.assertTrue(fix.usable)


class TestSlowdownAndCoast(unittest.TestCase):
  def setUp(self):
    self.ctl = RamHdGpsLong()

  def test_slowdown_starts_early_enough(self):
    v = 55.0 * MPH_TO_MS
    target = S1["target_mph"] * MPH_TO_MS
    need = decel_distance_m(v, target, SLOWDOWN_DECEL)
    self.assertGreater(need, 200.0)
    # Far out the profile cap may already be on, but it must not demand decel yet.
    far = _fix_at(_point_along(S1, -850), S1["approach_bearing_deg"], speed_ms=v)
    cmd = self.ctl.update(far, v, False, 0.05, now=1.0)
    if cmd.active:
      self.assertIsNone(cmd.a_request)
      self.assertGreater(cmd.v_cap, v)
    # Inside the 1 m/s^2 window: slowdown active, cap at or below current speed.
    near_along = -(need - 10.0)
    near = _fix_at(_point_along(S1, near_along), S1["approach_bearing_deg"], speed_ms=v)
    cmd = self.ctl.update(near, v, False, 0.05, now=2.0)
    self.assertTrue(cmd.active)
    self.assertEqual(cmd.mode, "slowdown")
    self.assertLessEqual(cmd.v_cap, v + 1e-6)
    self.assertIsNotNone(cmd.a_request)
    self.assertGreaterEqual(cmd.a_request, -SLOWDOWN_DECEL - 1e-6)
    self.assertLessEqual(cmd.a_request, 0.0)

  def test_slowdown_holds_then_releases(self):
    v = S1["target_mph"] * MPH_TO_MS
    at_spot = _fix_at(_point_along(S1, 0), S1["approach_bearing_deg"], speed_ms=v)
    cmd = self.ctl.update(at_spot, v, False, 0.05, now=1.0)
    self.assertTrue(cmd.active)
    self.assertEqual(cmd.mode, "hold")
    self.assertAlmostEqual(cmd.v_cap, v, places=3)

    hold = _fix_at(_point_along(S1, 50), S1["approach_bearing_deg"], speed_ms=v)
    cmd = self.ctl.update(hold, v, False, 0.05, now=2.0)
    self.assertTrue(cmd.active)
    self.assertEqual(cmd.mode, "hold")

    after = _fix_at(_point_along(S1, S1["hold_after_m"] + 50), S1["approach_bearing_deg"], speed_ms=v)
    cmd = self.ctl.update(after, v, False, 0.05, now=3.0)
    # Past the hold window the cap releases smoothly rather than jumping off.
    self.assertTrue(cmd.active)
    self.assertEqual(cmd.mode, "release")
    self.assertGreater(cmd.v_cap, v)

  def test_never_raises_planner_accel_or_speed(self):
    v = 50.0 * MPH_TO_MS
    near = _fix_at(_point_along(S1, -150), S1["approach_bearing_deg"], speed_ms=v)
    self.ctl.update(near, v, False, 0.05, now=1.0)
    a, v_cruise = self.ctl.apply(-1.6, 30.0)
    self.assertLessEqual(a, -1.6 + 1e-9)
    self.assertLessEqual(v_cruise, 30.0)
    a2, v2 = self.ctl.apply(0.8, 12.0)
    self.assertLessEqual(a2, 0.8)
    self.assertLessEqual(v2, 12.0)

  def test_coast_window_and_resume(self):
    v = 55.0 * MPH_TO_MS
    start = _fix_at(_point_along(L3, -200), L3["approach_bearing_deg"], speed_ms=v)
    cmd = self.ctl.update(start, v, False, 0.05, now=1.0)
    self.assertTrue(cmd.active)
    self.assertEqual(cmd.mode, "coast")
    self.assertEqual(cmd.feature_id, "L3")
    a = 0.7
    for _ in range(40):
      a, _ = self.ctl.apply(0.7, 25.0)
    self.assertLessEqual(a, COAST_ACCEL + 1e-9)
    # Planner wanting more decel still wins, even while the GPS ramp is active.
    a_hard, _ = self.ctl.apply(-1.8, 25.0)
    self.assertAlmostEqual(a_hard, -1.8)

    after = _fix_at(_point_along(L3, -COAST_END_M + 15), L3["approach_bearing_deg"], speed_ms=v)
    cmd = self.ctl.update(after, v, False, 0.05, now=2.0)
    self.assertFalse(cmd.active)
    self.assertNotEqual(cmd.mode, "coast")

  def test_gas_cancels_coast_for_this_pass(self):
    v = 50.0 * MPH_TO_MS
    pt = _point_along(L3, -200)
    cmd = self.ctl.update(_fix_at(pt, L3["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=1.0)
    self.assertEqual(cmd.mode, "coast")
    cmd = self.ctl.update(_fix_at(pt, L3["approach_bearing_deg"], speed_ms=v), v, True, 0.05, now=1.1)
    self.assertFalse(cmd.active)
    self.assertTrue(cmd.cancelled, cmd)
    # Still cancelled later in the same window, even after gas is released.
    later = _point_along(L3, -140)
    cmd = self.ctl.update(_fix_at(later, L3["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=2.0)
    self.assertFalse(cmd.active)
    self.assertTrue(cmd.cancelled)

  def test_gps_loss_releases_slowdown(self):
    v = 50.0 * MPH_TO_MS
    near = _fix_at(_point_along(S1, -150), S1["approach_bearing_deg"], speed_ms=v)
    cmd = self.ctl.update(near, v, False, 0.05, now=1.0)
    self.assertTrue(cmd.active)
    lost = _fix_at(_point_along(S1, -140), S1["approach_bearing_deg"], speed_ms=v, has_fix=False)
    cmd = self.ctl.update(lost, v, False, 0.2, now=1.2)
    self.assertEqual(cmd.mode, "release")
    self.assertGreater(cmd.v_cap, self.ctl._v_cap - 1.0)

  def test_lights_12_and_13_do_not_overlap_coast(self):
    v = 25.0 * MPH_TO_MS
    # Sitting at light 12, heading east: light 13 must not coast yet.
    at_l12 = _fix_at(_point_along(L12, -20), L12["approach_bearing_deg"], speed_ms=0.2)
    cmd = self.ctl.update(at_l12, 0.2, False, 0.05, now=1.0)
    self.assertNotEqual(cmd.feature_id, "L13")
    self.assertNotEqual(cmd.mode, "coast")

    # After the turn, light 13 coast window.
    ctl = RamHdGpsLong()
    in_l13 = _fix_at(_point_along(L13, -120), L13["approach_bearing_deg"], speed_ms=v)
    cmd = ctl.update(in_l13, v, False, 0.05, now=2.0)
    self.assertEqual(cmd.mode, "coast")
    self.assertEqual(cmd.feature_id, "L13")

  def test_coast_does_not_block_launch_from_stop(self):
    # Stopped in a queue inside the coast window: no coast cap, planner may accelerate.
    pt = _point_along(L3, -200)
    cmd = self.ctl.update(_fix_at(pt, L3["approach_bearing_deg"], speed_ms=0.0), 0.0, False, 0.05, now=1.0)
    self.assertNotEqual(cmd.mode, "coast")
    self.assertFalse(cmd.active)
    a, _ = self.ctl.apply(0.8, 25.0)
    self.assertAlmostEqual(a, 0.8)

  def test_coast_ends_when_speed_drops_below_threshold(self):
    v = 40.0 * MPH_TO_MS
    pt = _point_along(L3, -200)
    cmd = self.ctl.update(_fix_at(pt, L3["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=1.0)
    self.assertEqual(cmd.mode, "coast")
    slow = 12.0 * MPH_TO_MS
    cmd = self.ctl.update(_fix_at(pt, L3["approach_bearing_deg"], speed_ms=slow), slow, False, 0.05, now=1.1)
    self.assertNotEqual(cmd.mode, "coast")
    self.assertFalse(cmd.active)
    # Stays ended for this pass even if speed comes back up.
    cmd = self.ctl.update(_fix_at(pt, L3["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=1.2)
    self.assertNotEqual(cmd.mode, "coast")
    a, _ = self.ctl.apply(0.6, 25.0)
    self.assertGreater(a, COAST_ACCEL)

  def test_gps_accel_ramps_in_and_out(self):
    v = 50.0 * MPH_TO_MS
    pt = _point_along(L3, -200)
    self.ctl.update(_fix_at(pt, L3["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=1.0)
    a1, _ = self.ctl.apply(0.7, 25.0)
    # First sample must not jump straight to the coast request.
    self.assertGreater(a1, COAST_ACCEL + 0.2)
    self.assertLessEqual(a1, 0.7)
    self.assertAlmostEqual(0.7 - a1, GPS_JERK * 0.05, places=5)
    a = a1
    for i in range(40):
      a, _ = self.ctl.apply(0.7, 25.0)
    self.assertLessEqual(a, COAST_ACCEL + 1e-9)
    # Leaving the window ramps the GPS constraint out instead of releasing in one step.
    after = _point_along(L3, -COAST_END_M + 15)
    self.ctl.update(_fix_at(after, L3["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=2.0)
    a_out, _ = self.ctl.apply(0.7, 25.0)
    self.assertLess(a_out, 0.7)
    self.assertGreater(a_out, COAST_ACCEL - 1e-6)
    # A stronger planner decel is never softened by the ramp.
    a_hard, _ = self.ctl.apply(-1.8, 25.0)
    self.assertAlmostEqual(a_hard, -1.8)

  def test_approach_cap_holds_when_already_below_target(self):
    target = S1["target_mph"] * MPH_TO_MS
    v_slow = 15.0 * MPH_TO_MS
    self.assertLess(v_slow, target)
    # First pass a faster approach so the slowdown window is open, then drop below target.
    v_fast = 50.0 * MPH_TO_MS
    self.ctl.update(_fix_at(_point_along(S1, -250), S1["approach_bearing_deg"], speed_ms=v_fast),
                    v_fast, False, 0.05, now=1.0)
    cmd = self.ctl.update(_fix_at(_point_along(S1, -150), S1["approach_bearing_deg"], speed_ms=v_slow),
                          v_slow, False, 0.05, now=2.0)
    self.assertTrue(cmd.active)
    self.assertEqual(cmd.mode, "slowdown")
    dist = 150.0
    v_profile = math.sqrt(target * target + 2.0 * SLOWDOWN_DECEL * dist)
    self.assertLessEqual(cmd.v_cap, v_profile + 0.5)
    _, v_capped = self.ctl.apply(0.8, 25.0)
    self.assertLessEqual(v_capped, cmd.v_cap + 1e-6)
    self.assertLess(v_capped, 25.0)

  def test_jerk_limiter_does_not_inherit_planner_braking(self):
    v = 50.0 * MPH_TO_MS
    pt = _point_along(L3, -200)
    self.ctl.update(_fix_at(pt, L3["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=1.0)
    # Coast starts while the planner is already hard-braking.
    a, _ = self.ctl.apply(-2.0, 25.0)
    self.assertAlmostEqual(a, -2.0)
    self.assertIsNotNone(self.ctl._a_gps)
    self.assertGreaterEqual(self.ctl._a_gps, COAST_ACCEL - 1e-9)
    # Planner releases to +0.5: GPS may coast, but must not keep the planner's -2.0.
    a, _ = self.ctl.apply(0.5, 25.0)
    self.assertGreaterEqual(a, COAST_ACCEL - 1e-9)
    self.assertGreaterEqual(self.ctl._a_gps, COAST_ACCEL - 1e-9)
    for _ in range(40):  # 2 s
      a, _ = self.ctl.apply(0.5, 25.0)
    self.assertGreaterEqual(a, COAST_ACCEL - 1e-9)
    self.assertLessEqual(a, COAST_ACCEL + 1e-6)

  def test_jerk_ramp_out_does_not_carry_planner_braking(self):
    v = 50.0 * MPH_TO_MS
    pt = _point_along(L3, -200)
    self.ctl.update(_fix_at(pt, L3["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=1.0)
    self.ctl.apply(-2.0, 25.0)
    after = _point_along(L3, -COAST_END_M + 15)
    self.ctl.update(_fix_at(after, L3["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=2.0)
    a, _ = self.ctl.apply(0.5, 25.0)
    # After GPS ends, leftover planner braking must not keep the truck slowed by GPS.
    self.assertGreater(a, -0.3)
    self.assertLessEqual(a, 0.5)

  def test_slow_label_only_when_cap_binds_and_hidden_on_release(self):
    v = 55.0 * MPH_TO_MS
    v_cruise = 60.0 * MPH_TO_MS
    far = _fix_at(_point_along(S1, -850), S1["approach_bearing_deg"], speed_ms=v)
    cmd = self.ctl.update(far, v, False, 0.05, now=1.0, v_cruise=v_cruise)
    # Cap is well above current and set speed: no SLOW label yet.
    if cmd.active:
      self.assertEqual(cmd.label, "")
    near = _fix_at(_point_along(S1, -150), S1["approach_bearing_deg"], speed_ms=v)
    cmd = self.ctl.update(near, v, False, 0.05, now=2.0, v_cruise=v_cruise)
    self.assertTrue(cmd.active)
    self.assertTrue(cmd.label.startswith("SLOW"), cmd)
    after = _fix_at(_point_along(S1, S1["hold_after_m"] + 50), S1["approach_bearing_deg"], speed_ms=S1["target_mph"] * MPH_TO_MS)
    cmd = self.ctl.update(after, S1["target_mph"] * MPH_TO_MS, False, 0.05, now=3.0, v_cruise=v_cruise)
    self.assertEqual(cmd.mode, "release")
    self.assertEqual(cmd.label, "")

  def test_coast_shows_when_approach_cap_is_not_binding(self):
    # L10 sits on the S3 approach. At highway speed the S3 cap is not binding yet.
    v = 60.0 * MPH_TO_MS
    v_cruise = 65.0 * MPH_TO_MS
    l10 = next(s for s in SPOTS["lights"] if s["id"] == 10)
    pt = _point_along(l10, -200)
    cmd = self.ctl.update(_fix_at(pt, l10["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=1.0, v_cruise=v_cruise)
    self.assertEqual(cmd.mode, "coast")
    self.assertEqual(cmd.label, "COAST")
    self.assertTrue(self.ctl.coasting_ids)
    self.assertTrue(self.ctl.leaves_cruise(v_cruise))

  def test_unset_set_speed_does_not_show_slow_early(self):
    self.assertIsNone(valid_set_speed_ms(255))
    self.assertIsNone(valid_set_speed_ms(570))
    self.assertIsNone(valid_set_speed_ms(0))
    self.assertAlmostEqual(valid_set_speed_ms(100), 100 / 3.6)
    v = 55.0 * MPH_TO_MS
    far = _fix_at(_point_along(S1, -850), S1["approach_bearing_deg"], speed_ms=v)
    # 255 kph unset sentinel must not count as a set speed below the approach cap.
    cmd = self.ctl.update(far, v, False, 0.05, now=1.0, v_cruise=255 / 3.6)
    if cmd.active:
      self.assertEqual(cmd.label, "")
    cmd = self.ctl.update(far, v, False, 0.05, now=1.1, v_cruise=570 / 3.6)
    if cmd.active:
      self.assertEqual(cmd.label, "")

  def test_gps_request_easing_ramps_instead_of_jumping(self):
    v = 50.0 * MPH_TO_MS
    pt = _point_along(L3, -200)
    self.ctl.update(_fix_at(pt, L3["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=1.0)
    for _ in range(40):
      self.ctl.apply(0.7, 25.0)
    self.assertAlmostEqual(self.ctl._a_gps, COAST_ACCEL, places=5)
    # GPS eases its own request while still active.
    self.ctl.command.a_limit = -0.10
    self.ctl.command.a_request = -0.10
    a, _ = self.ctl.apply(0.7, 25.0)
    # One jerk step up from the previous GPS request, not a jump to the eased request.
    self.assertAlmostEqual(a, COAST_ACCEL + GPS_JERK * 0.05, places=5)
    self.assertLess(a, -0.10)

  def test_update_targets_leaves_cruise_on_binding_slowdown(self):
    # Exercise LongitudinalPlannerSP.update_targets, not only leaves_cruise().
    try:
      from openpilot.cereal import custom
      from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
    except Exception as exc:
      self.skipTest(f"planner imports unavailable: {exc}")
    LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
    planner = LongitudinalPlannerSP.__new__(LongitudinalPlannerSP)
    planner.dt = 0.05
    planner.gps_long = RamHdGpsLong()
    planner.source = LongitudinalPlanSource.cruise
    planner.output_v_target = 0.0
    planner.output_a_target = 0.0
    planner.resolver = SimpleNamespace(
      update=lambda *a, **k: None,
      speed_limit_valid=False, speed_limit_last_valid=False,
      speed_limit=0.0, speed_limit_final_last=0.0, distance=0.0,
    )
    planner.scc = SimpleNamespace(
      update=lambda *a, **k: None,
      vision=SimpleNamespace(output_v_target=1e3, output_a_target=0.0),
      map=SimpleNamespace(output_v_target=1e3, output_a_target=0.0),
    )
    planner.sla = SimpleNamespace(
      update=lambda *a, **k: None,
      output_v_target=1e3, output_a_target=0.0,
    )
    planner.events_sp = SimpleNamespace()

    v = 55.0 * MPH_TO_MS
    v_cruise = 60.0 * MPH_TO_MS
    pt = _point_along(S1, -150)
    gps = SimpleNamespace(latitude=pt[0], longitude=pt[1], bearingDeg=S1["approach_bearing_deg"],
                          speed=v, hasFix=True, horizontalAccuracy=3.0, bearingAccuracyDeg=4.0)
    cs = SimpleNamespace(vCruise=60.0 * 1.609344, vCruiseCluster=60.0 * 1.609344, gasPressed=False)
    sm = {
      "carState": cs,
      "carControl": SimpleNamespace(enabled=True, cruiseControl=SimpleNamespace(override=False)),
      "gpsLocationExternal": gps,
    }
    v_out, _ = planner.update_targets(sm, v, 0.0, v_cruise)
    self.assertLess(v_out, v_cruise)
    self.assertEqual(planner.source, LongitudinalPlanSource.speedLimitAssist)
    self.assertTrue(planner.gps_long.leaves_cruise(v_cruise))

  def test_failure_fails_safe(self):
    self.ctl.spots = {"slowdowns": [{"id": 1}], "lights": []}  # malformed
    cmd = self.ctl.update(_fix_at(_point_along(S1, -100), 89.0), 20.0, False, 0.05, now=1.0)
    self.assertFalse(cmd.active)
    a, v = self.ctl.apply(-0.4, 25.0)
    self.assertEqual((a, v), (-0.4, 25.0))


class TestNoLeadUnchangedElsewhere(unittest.TestCase):
  def test_no_lead_floor_still_applies_away_from_gps(self):
    # Existing floor: no lead, cruise, small overspeed -> coast-level floor.
    a = limit_no_lead_decel(-0.4, 20.0, 20.0, has_lead=False, plan_cruise=True)
    self.assertEqual(a, NO_LEAD_COAST_ACCEL)

  def test_gps_apply_runs_after_floor_and_can_slow(self):
    ctl = RamHdGpsLong()
    v = 50.0 * MPH_TO_MS
    ctl.update(_fix_at(_point_along(S1, -120), S1["approach_bearing_deg"], speed_ms=v), v, False, 0.05, now=1.0)
    floored = limit_no_lead_decel(-1.0, v, v, has_lead=False, plan_cruise=True)
    self.assertEqual(floored, NO_LEAD_COAST_ACCEL)
    applied = floored
    for _ in range(40):
      applied, _ = ctl.apply(floored, v)
    self.assertLess(applied, floored)
    self.assertGreaterEqual(applied, -SLOWDOWN_DECEL - 1e-6)

  def test_only_ram_hd_openpilot_long(self):
    cp = SimpleNamespace(brand="chrysler", carFingerprint="RAM_HD_5TH_GEN", openpilotLongitudinalControl=True)
    self.assertTrue(is_ram_hd_long(cp))
    cp.openpilotLongitudinalControl = False
    self.assertFalse(is_ram_hd_long(cp))


class TestReplayDrive(unittest.TestCase):
  def test_dec29_drive_activates_each_spot_and_light_once(self):
    csv_path = next((p for p in CSV_CANDIDATES if p and Path(p).is_file()), None)
    if csv_path is None:
      self.skipTest("dec29_drive.csv is not present")
    samples = replay_drive(csv_path)
    summary = summarize_replay(samples, SPOTS)
    self.assertEqual(summary["false_active"], 0)
    for row in summary["slowdowns"]:
      self.assertEqual(row["activations"], 1, row)
      self.assertIsNotNone(row["t_start"], row)
    for row in summary["lights"]:
      self.assertEqual(row["activations"], 1, row)
      self.assertIsNotNone(row["t_start"], row)
      # Coast, when it ran, stayed in the mapped window.
      if row["along_start"] is not None and not row["cancelled"]:
        light = next(L for L in SPOTS["lights"] if f"L{L['id']}" == row["id"])
        self.assertGreaterEqual(row["along_start"], -light["coast_start_m"] - 30.0, row)
        self.assertLessEqual(row["along_end"], -COAST_END_M + 30.0, row)


if __name__ == "__main__":
  unittest.main()
