"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace
from unittest import mock

import numpy as np

from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase

from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import (
  AccelBoostSP, ACCEL_BOOST_MAX, FAR_LEAD_DEADBAND, FAR_LEAD_DEADBAND_D, LEAD_SPEED_DELTA, lead_speed_delta,
)


def make_sm(brake_prob=0.05, gas_prob=0.3, lat_accel=0.0, v_ego=30.0, personality=0, enabled=True, should_stop=False, lead_v=None, lead_d=40.0):
  meta = SimpleNamespace(disengagePredictions=SimpleNamespace(brakePressProbs=[0.0, brake_prob, 0.0, 0.0, 0.0, 0.0],
                                                              gasPressProbs=[0.0, gas_prob, 0.0, 0.0, 0.0, 0.0]))
  action = SimpleNamespace(shouldStop=should_stop, desiredCurvature=lat_accel / v_ego ** 2)
  return {'modelV2': SimpleNamespace(meta=meta, action=action), 'carState': SimpleNamespace(vEgo=v_ego),
          'selfdriveState': SimpleNamespace(enabled=enabled, personality=personality),
          'radarState': SimpleNamespace(leadOne=SimpleNamespace(present=lead_v is not None, vLead=lead_v or 0.0, dRel=lead_d))}


def settle(sm, frames=100, far=False):
  boost = AccelBoostSP(far_lead_deadband=far)
  for _ in range(frames):
    boost.update(sm, 0.0, 9.0, 9.0)
  return boost.total_boost


class TestAccelBoostSP(OpenpilotTestCase):
  @parameterized.expand([(0,), (1,), (2,)])
  def test_personality_max(self, personality):
    assert abs(settle(make_sm(personality=personality)) - ACCEL_BOOST_MAX[personality]) < 1e-6

  def test_brake_gate_closes(self):
    assert settle(make_sm(brake_prob=0.5)) == 0.0

  def test_gas_reopens(self):
    assert abs(settle(make_sm(brake_prob=0.5, gas_prob=0.9)) - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_should_stop(self):
    assert settle(make_sm(gas_prob=0.9, should_stop=True)) == 0.0

  @parameterized.expand([(1.5, 1.0), (2.0, 0.5), (2.5, 0.0), (-2.0, 0.5)])
  def test_curve_fade(self, lat_accel, scale):
    assert abs(settle(make_sm(lat_accel=lat_accel)) - scale * ACCEL_BOOST_MAX[0]) < 1e-6

  def test_low_speed(self):
    assert settle(make_sm(v_ego=0.5)) == 0.0

  def test_no_lead_unchanged(self):
    assert abs(settle(make_sm(lead_v=None)) - ACCEL_BOOST_MAX[0]) < 1e-6

  @parameterized.expand([(31.0, 1.0), (30.5, 1.0), (30.0, 0.5), (29.5, 0.0), (28.0, 0.0)])
  def test_lead_speed_fade(self, lead_v, scale):
    # ego 30 m/s: full boost with the lead 0.5 m/s or more faster, none once ego is 0.5 m/s or more faster
    assert abs(settle(make_sm(v_ego=30.0, lead_v=lead_v)) - scale * ACCEL_BOOST_MAX[0]) < 1e-6

  def test_lead_faster_keeps_full_boost(self):
    assert abs(settle(make_sm(v_ego=20.0, lead_v=21.0)) - ACCEL_BOOST_MAX[0]) < 1e-6

  def test_lead_closing_no_boost(self):
    assert settle(make_sm(v_ego=22.0, lead_v=20.0)) == 0.0

  def test_lead_closing_releases_boost(self):
    boost = AccelBoostSP()
    for _ in range(100):
      boost.update(make_sm(v_ego=20.0), 0.0, 9.0, 9.0)
    assert abs(boost.total_boost - ACCEL_BOOST_MAX[0]) < 1e-6
    for _ in range(int(ACCEL_BOOST_MAX[0] / (1.0 * DT_MDL)) + 2):
      boost.update(make_sm(v_ego=22.0, lead_v=20.0), 0.0, 9.0, 9.0)
    assert boost.total_boost == 0.0

  # --- Ram HD far-lead deadband (STE-16): vision-only far leads read 2-5 mph slow, which shut the boost gate ---
  def test_far_slow_reading_lead_keeps_the_boost_on(self):
    # 110 m, ego 35 m/s (78 mph), lead reads 4 mph (1.79 m/s) slow: the reading is inside the 4.5 m/s deadband
    sm = make_sm(v_ego=35.0, lead_v=35.0 - 1.79, lead_d=110.0)
    assert settle(sm) == 0.0  # today / other cars: the gate is shut
    assert abs(settle(sm, far=True) - 0.5 * ACCEL_BOOST_MAX[0]) < 1e-6  # Ram HD: a lead at our speed's gate, boost on

  @parameterized.expand([(0.0,), (0.1,), (0.447,), (0.8,), (-1.0,), (-5.0,)])
  def test_inside_55_m_identical(self, closing):
    for d in (10.0, 25.0, 40.0, 54.9, 55.0):
      sm = make_sm(v_ego=30.0, lead_v=30.0 - closing, lead_d=d)
      assert settle(sm, far=True) == settle(sm, far=False)

  def test_lead_40_m_reading_1_mph_slow_unchanged(self):
    sm = make_sm(v_ego=30.0, lead_v=30.0 - 0.447, lead_d=40.0)
    expect = float(np.interp(0.447, LEAD_SPEED_DELTA, [1.0, 0.0])) * ACCEL_BOOST_MAX[0]
    assert abs(settle(sm, far=False) - expect) < 1e-6 and abs(settle(sm, far=True) - expect) < 1e-6

  @parameterized.expand([(0.0, 95.0), (10.0, 95.0), (20.0, 100.0), (23.0, 150.0), (0.0, 60.0)])
  def test_stopped_or_much_slower_lead_still_shuts_the_boost_off(self, lead_v, lead_d):
    # ego 30 m/s: stopped, 20 m/s slower, 7 m/s (16 mph) slower beyond the deadband, ...
    assert settle(make_sm(v_ego=30.0, lead_v=lead_v, lead_d=lead_d), far=True) == 0.0

  def test_deadband_then_closing_speed_hands_over_smoothly(self):
    # 100 m: deadband 4.5 m/s. Boost scale 0.5 at 4.5 m/s closing, falling to 0 by 5.0, never more than the 0.5 at our speed
    prev = None
    for closing in np.arange(-2.0, 7.0, 0.25):
      b = settle(make_sm(v_ego=30.0, lead_v=30.0 - closing, lead_d=100.0), far=True)
      if prev is not None:
        assert b <= prev + 1e-9  # monotone: a slower reading never gets more boost
      prev = b
    assert settle(make_sm(v_ego=30.0, lead_v=30.0 - 5.0, lead_d=100.0), far=True) == 0.0

  def test_lead_at_or_above_our_speed_untouched_far(self):
    for lead_v, scale in ((30.0, 0.5), (30.5, 1.0), (33.0, 1.0)):
      assert abs(settle(make_sm(v_ego=30.0, lead_v=lead_v, lead_d=120.0), far=True) - scale * ACCEL_BOOST_MAX[0]) < 1e-6

  def test_deadband_fades_in_with_distance(self):
    # lead reads 2 m/s slow: gate at 55 m is shut (as today), at 76 m (3.5 m/s) it is the at-our-speed gate
    def sm(d):
      return make_sm(v_ego=30.0, lead_v=28.0, lead_d=d)
    assert settle(sm(55.0), far=True) == 0.0
    assert settle(sm(65.5), far=True) == 0.0 + float(np.interp(0.25, LEAD_SPEED_DELTA, [1.0, 0.0])) * ACCEL_BOOST_MAX[0]
    assert abs(settle(sm(76.0), far=True) - 0.5 * ACCEL_BOOST_MAX[0]) < 1e-6
    assert abs(settle(sm(300.0), far=True) - 0.5 * ACCEL_BOOST_MAX[0]) < 1e-6

  def test_non_ram_hd_unchanged_everywhere(self):
    # flag off == the original gate, interp(vEgo - vLead, (-0.5, 0.5), (1, 0)), at every distance and closing speed
    for d in (5.0, 40.0, 76.0, 110.0, 200.0):
      for closing in (-3.0, -0.5, 0.0, 0.3, 1.8, 4.5, 9.0, 30.0):
        sm = make_sm(v_ego=31.0, lead_v=31.0 - closing, lead_d=d)
        expect = float(np.interp(closing, LEAD_SPEED_DELTA, [1.0, 0.0])) * ACCEL_BOOST_MAX[0]
        assert abs(settle(sm) - expect) < 1e-6
        assert abs(settle(sm, far=False) - expect) < 1e-6

  def test_no_lead_unchanged_ram_hd(self):
    assert settle(make_sm(lead_v=None), far=True) == settle(make_sm(lead_v=None), far=False) == ACCEL_BOOST_MAX[0]

  def test_lead_speed_delta(self):
    assert lead_speed_delta(30.0, 28.0, 110.0) == 2.0  # off: raw
    assert lead_speed_delta(30.0, 28.0, 110.0, True) == 0.0
    assert lead_speed_delta(30.0, 31.0, 110.0, True) == -1.0  # faster lead: raw
    assert abs(lead_speed_delta(30.0, 0.0, 95.0, True) - (30.0 - (3.5 + 19.0 / 24.0))) < 1e-9  # db(95 m) = 4.29 m/s
    assert FAR_LEAD_DEADBAND_D == (55.0, 76.0, 100.0) and FAR_LEAD_DEADBAND == (0.0, 3.5, 4.5)

  def test_planner_gates_it_to_ram_hd_long(self):
    from opendbc.car.chrysler.values import CAR
    from openpilot.sunnypilot.selfdrive.controls.lib import longitudinal_planner as lp

    def far_flag(brand, fingerprint, long=True):
      cp = SimpleNamespace(brand=brand, carFingerprint=fingerprint, openpilotLongitudinalControl=long)
      with mock.patch.multiple(lp, EventsSP=mock.DEFAULT, SpeedLimitResolver=mock.DEFAULT, SmartCruiseControl=mock.DEFAULT,
                               SpeedLimitAssist=mock.DEFAULT, E2EAlertsHelper=mock.DEFAULT, get_active_bundle=lambda: None):
        return lp.LongitudinalPlannerSP(cp, SimpleNamespace(), SimpleNamespace()).accel_boost_sp.far_lead_deadband
    assert far_flag("chrysler", CAR.RAM_HD_5TH_GEN) is True
    assert far_flag("chrysler", CAR.RAM_HD_5TH_GEN, long=False) is False
    assert far_flag("chrysler", CAR.RAM_1500_5TH_GEN) is False
    assert far_flag("chrysler", CAR.CHRYSLER_PACIFICA_2018) is False
    assert far_flag("toyota", "TOYOTA_RAV4") is False

  def test_disabled_resets(self):
    boost = AccelBoostSP()
    for _ in range(100):
      boost.update(make_sm(), 0.0, 9.0, 9.0)
    assert boost.update(make_sm(enabled=False), 0.0, 9.0, 9.0) == 0.0
    assert boost.boost == 0.0 and boost.total_boost == 0.0

  def test_build_and_release_rates(self):
    boost = AccelBoostSP()
    boost.update(make_sm(), 0.0, 9.0, 9.0)
    assert abs(boost.total_boost - 0.01) < 1e-6
    for _ in range(100):
      boost.update(make_sm(), 0.0, 9.0, 9.0)
    boost.update(make_sm(brake_prob=0.5), 0.0, 9.0, 9.0)
    assert abs(boost.total_boost - (ACCEL_BOOST_MAX[0] - 0.05)) < 1e-6

  def test_param_switch(self):
    params = Params()
    boost = AccelBoostSP()
    params.put_bool("AccelBoostSP", True, block=True)
    assert boost.update_params() and boost.enabled
    for _ in range(100):
      boost.update(make_sm(), 0.0, 9.0, 9.0)
    params.put_bool("AccelBoostSP", False, block=True)
    for _ in range(int(PARAMS_UPDATE_PERIOD / DT_MDL) - 1):
      assert not boost.update_params()
    assert boost.update_params() and not boost.enabled
    assert boost.boost == 0.0 and boost.total_boost == 0.0
