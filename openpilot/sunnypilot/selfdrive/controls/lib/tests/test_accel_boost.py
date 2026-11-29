"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace

from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase

from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import AccelBoostSP, ACCEL_BOOST_MAX


def make_sm(brake_prob=0.05, gas_prob=0.3, lat_accel=0.0, v_ego=30.0, personality=0, enabled=True, should_stop=False, lead_v=None):
  meta = SimpleNamespace(disengagePredictions=SimpleNamespace(brakePressProbs=[0.0, brake_prob, 0.0, 0.0, 0.0, 0.0],
                                                              gasPressProbs=[0.0, gas_prob, 0.0, 0.0, 0.0, 0.0]))
  action = SimpleNamespace(shouldStop=should_stop, desiredCurvature=lat_accel / v_ego ** 2)
  return {'modelV2': SimpleNamespace(meta=meta, action=action), 'carState': SimpleNamespace(vEgo=v_ego),
          'selfdriveState': SimpleNamespace(enabled=enabled, personality=personality),
          'radarState': SimpleNamespace(leadOne=SimpleNamespace(present=lead_v is not None, vLead=lead_v or 0.0))}


def settle(sm, frames=100):
  boost = AccelBoostSP()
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
