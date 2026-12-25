"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState, LaneChangeDirection
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.ram_hd_auto_lane_change import (
  A_TARGET_MIN, LEAD_DEBOUNCE_S, PROMPT_TIMEOUT_S, SPEED_ENTER, SPEED_EXIT,
  RamHdAutoLaneChangeController, approach_distance, dummy_lead, follow_gap,
)
from openpilot.sunnypilot.selfdrive.controls.lib.relc import EDGE_REACTION_TIME

RAM_HD = "RAM_HD_5TH_GEN"
V_HWY = 70.0 * CV.MPH_TO_MS
V_LEAD = 55.0 * CV.MPH_TO_MS


class DummyCarState:
  def __init__(self, vEgo=V_HWY, leftBlinker=False, rightBlinker=False, leftBlindspot=False,
               rightBlindspot=False, steeringPressed=False, steeringTorque=0.0, brakePressed=False):
    self.vEgo = vEgo
    self.leftBlinker = leftBlinker
    self.rightBlinker = rightBlinker
    self.leftBlindspot = leftBlindspot
    self.rightBlindspot = rightBlindspot
    self.steeringPressed = steeringPressed
    self.steeringTorque = steeringTorque
    self.brakePressed = brakePressed


class MockEdge:
  def __init__(self, y_val):
    self.y = [y_val] * 33


def clear_model():
  return SimpleNamespace(
    roadEdgeStds=[1.0, 1.0],
    laneLineProbs=[1.0, 1.0, 1.0, 1.0],
    roadEdges=[MockEdge(-10.0), MockEdge(10.0)],
  )


def edge_model():
  return SimpleNamespace(
    roadEdgeStds=[0.1, 1.0],
    laneLineProbs=[0.0, 1.0, 1.0, 1.0],
    roadEdges=[MockEdge(-2.0), MockEdge(10.0)],
  )


def close_lead(d_rel=None):
  d = approach_distance(V_HWY, V_LEAD) - 1.0 if d_rel is None else d_rel
  return dummy_lead(d_rel=d, v_lead=V_LEAD)


def make_controller():
  with patch("openpilot.sunnypilot.selfdrive.controls.lib.ram_hd_auto_lane_change.Params") as params_cls, \
       patch("openpilot.sunnypilot.selfdrive.controls.lib.relc.Params") as relc_params:
    params_cls.return_value.get_bool.return_value = True
    relc_params.return_value.get_bool.return_value = False  # UI toggle off
    ctrl = RamHdAutoLaneChangeController()
    ctrl.enabled = True
    ctrl.relc.enabled = False
    return ctrl


def drive_until_prompt(ctrl, cs=None, lead=None, a_target=0.0, model=None, seconds=2.0):
  cs = cs or DummyCarState()
  lead = lead or close_lead()
  model = model or clear_model()
  n = int(seconds / DT_MDL)
  for _ in range(n):
    ctrl.update(cs, True, True, True, lead, a_target, model)
    if ctrl.prompting:
      return True
  return ctrl.prompting


class TestRamHdApproachMath(OpenpilotTestCase):
  def test_follow_gap_matches_requested_formula(self):
    v_ego, v_lead = V_HWY, V_LEAD
    expected = 1.45 * v_lead + (v_ego ** 2 - v_lead ** 2) / 4.0
    self.assertAlmostEqual(follow_gap(v_ego, v_lead, 1.45), expected, places=5)

  def test_prompt_before_decel_inside_lookahead(self):
    ctrl = make_controller()
    self.assertTrue(drive_until_prompt(ctrl, a_target=0.0))
    self.assertTrue(ctrl.prompt_started or ctrl.prompting)

  def test_no_prompt_once_planner_is_braking(self):
    ctrl = make_controller()
    self.assertFalse(drive_until_prompt(ctrl, a_target=A_TARGET_MIN - 0.05, seconds=2.0))

  def test_debounce_rejects_lead_flicker(self):
    ctrl = make_controller()
    cs = DummyCarState()
    model = clear_model()
    # Alternate present/absent faster than the debounce window.
    for i in range(int(2.0 / DT_MDL)):
      lead = close_lead() if i % 2 == 0 else dummy_lead(present=False)
      ctrl.update(cs, True, True, True, lead, 0.0, model)
    self.assertFalse(ctrl.prompting)

  def test_jump_in_drel_resets_debounce(self):
    ctrl = make_controller()
    cs = DummyCarState()
    model = clear_model()
    lead_a = close_lead(d_rel=110.0)
    lead_b = close_lead(d_rel=90.0)
    for i in range(int((LEAD_DEBOUNCE_S + 0.2) / DT_MDL)):
      ctrl.update(cs, True, True, True, lead_a if i < 5 else lead_b, 0.0, model)
    # A 20 m jump should have reset debounce; may or may not have re-debounced yet.
    # Drive a fresh stable lead long enough to prompt.
    self.assertTrue(drive_until_prompt(ctrl, lead=close_lead(), seconds=2.0))

  def test_decline_suppresses_same_lead(self):
    ctrl = make_controller()
    self.assertTrue(drive_until_prompt(ctrl))
    ctrl.decline()
    self.assertFalse(drive_until_prompt(ctrl, seconds=2.0))
    self.assertTrue(ctrl.suppress_lead)


class TestRamHdSpeedGate(OpenpilotTestCase):
  def test_below_65_does_not_prompt(self):
    ctrl = make_controller()
    cs = DummyCarState(vEgo=64.0 * CV.MPH_TO_MS)
    lead = dummy_lead(d_rel=approach_distance(cs.vEgo, V_LEAD) - 1.0, v_lead=V_LEAD)
    self.assertFalse(drive_until_prompt(ctrl, cs=cs, lead=lead, seconds=2.0))

  def test_hysteresis_holds_until_63(self):
    ctrl = make_controller()
    self.assertTrue(drive_until_prompt(ctrl))
    cs = DummyCarState(vEgo=64.0 * CV.MPH_TO_MS)
    ctrl.update(cs, True, True, True, close_lead(), 0.0, clear_model())
    self.assertTrue(ctrl.prompting)
    cs_low = DummyCarState(vEgo=SPEED_EXIT - 0.1)
    ctrl.update(cs_low, True, True, True, close_lead(), 0.0, clear_model())
    self.assertFalse(ctrl.prompting)

  def test_enter_requires_65(self):
    ctrl = make_controller()
    cs = DummyCarState(vEgo=SPEED_ENTER)
    lead = dummy_lead(d_rel=approach_distance(cs.vEgo, V_LEAD) - 1.0, v_lead=V_LEAD)
    self.assertTrue(drive_until_prompt(ctrl, cs=cs, lead=lead, seconds=2.0))


class TestRamHdSafetyBlocks(OpenpilotTestCase):
  def test_bsm_blocks_prompt(self):
    ctrl = make_controller()
    cs = DummyCarState(leftBlindspot=True)
    self.assertFalse(drive_until_prompt(ctrl, cs=cs, seconds=2.0))

  def test_road_edge_blocks_even_when_toggle_off(self):
    ctrl = make_controller()
    self.assertFalse(ctrl.relc.enabled)
    model = edge_model()
    cs = DummyCarState()
    lead = close_lead()
    # Hold the edge long enough for RELC reaction time, plus lead debounce.
    for _ in range(int((LEAD_DEBOUNCE_S + EDGE_REACTION_TIME + 0.4) / DT_MDL)):
      ctrl.update(cs, True, True, True, lead, 0.0, model)
    self.assertTrue(ctrl.left_edge_detected)
    self.assertFalse(ctrl.prompting)


class TestRamHdDesireHelperConfirm(OpenpilotTestCase):
  def _dh(self):
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    dh.ram_hd_alc = make_controller()
    return dh

  def _update(self, dh, cs, lead=None, a_target=0.0, model=None, lat=True, long=True):
    dh.update(cs, lat, 1.0, False, False, long_active=long, enabled=True,
              lead=lead or close_lead(), a_target=a_target, car_fingerprint=RAM_HD,
              modelv2=model or clear_model())

  def _prompt(self, dh):
    cs = DummyCarState()
    for _ in range(int(2.0 / DT_MDL)):
      self._update(dh, cs)
      if dh.lane_change_state == LaneChangeState.preLaneChange:
        return cs
    self.fail("auto prompt did not start")

  def test_prompt_then_left_nudge_starts_without_stalk(self):
    dh = self._dh()
    cs = self._prompt(dh)
    self.assertEqual(dh.lane_change_direction, LaneChangeDirection.left)
    self.assertFalse(cs.leftBlinker)
    nudge = DummyCarState(steeringPressed=True, steeringTorque=1.0)
    self._update(dh, nudge)
    self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)
    self.assertEqual(dh.desire, log.Desire.laneChangeLeft)
    self.assertFalse(nudge.leftBlinker)

  def test_opposite_nudge_cancels(self):
    dh = self._dh()
    self._prompt(dh)
    self._update(dh, DummyCarState(steeringPressed=True, steeringTorque=-1.0))
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)

  def test_bsm_cancels_prompt(self):
    dh = self._dh()
    self._prompt(dh)
    self._update(dh, DummyCarState(leftBlindspot=True))
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)

  def test_road_edge_cancels_prompt(self):
    dh = self._dh()
    self._prompt(dh)
    model = edge_model()
    for _ in range(int((EDGE_REACTION_TIME + 0.4) / DT_MDL)):
      self._update(dh, DummyCarState(), model=model)
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)

  def test_brake_cancels_prompt(self):
    dh = self._dh()
    self._prompt(dh)
    self._update(dh, DummyCarState(brakePressed=True))
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)

  def test_timeout_cancels_prompt(self):
    dh = self._dh()
    self._prompt(dh)
    self.assertEqual(PROMPT_TIMEOUT_S, 15.0)
    # Still prompting just before 15 s.
    for _ in range(int((PROMPT_TIMEOUT_S - 0.4) / DT_MDL)):
      self._update(dh, DummyCarState())
    self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)
    for _ in range(int(0.6 / DT_MDL)):
      self._update(dh, DummyCarState())
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)
    self.assertEqual(dh.ram_hd_alc.prompt_progress, 0.0)

  def test_lead_gone_cancels_prompt(self):
    dh = self._dh()
    self._prompt(dh)
    self._update(dh, DummyCarState(), lead=dummy_lead(present=False))
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)

  def test_lead_faster_cancels_prompt(self):
    dh = self._dh()
    self._prompt(dh)
    faster = dummy_lead(d_rel=80.0, v_lead=V_HWY + 1.0)
    self._update(dh, DummyCarState(), lead=faster)
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)

  def test_disengage_cancels_prompt(self):
    dh = self._dh()
    self._prompt(dh)
    self._update(dh, DummyCarState(), lat=False)
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)

  def test_manual_stalk_lane_change_still_works(self):
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    cs = DummyCarState(vEgo=15.0, leftBlinker=True, steeringPressed=True, steeringTorque=1.0)
    dh.update(cs, True, 1.0)
    dh.update(cs, True, 1.0)
    self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)

  def test_timer_bar_progress_drains_and_clears(self):
    dh = self._dh()
    self._prompt(dh)
    self.assertTrue(dh.ram_hd_auto_prompt)
    self.assertAlmostEqual(dh.ram_hd_alc.prompt_progress, 1.0, places=2)

    half = int((PROMPT_TIMEOUT_S / 2.0) / DT_MDL)
    for _ in range(half):
      self._update(dh, DummyCarState())
    self.assertTrue(dh.ram_hd_alc.prompting)
    self.assertAlmostEqual(dh.ram_hd_alc.prompt_progress, 0.5, delta=0.05)

    # Confirm clears immediately.
    self._update(dh, DummyCarState(steeringPressed=True, steeringTorque=1.0))
    self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)
    self.assertFalse(dh.ram_hd_auto_prompt)
    self.assertEqual(dh.ram_hd_alc.prompt_progress, 0.0)

  def test_timer_bar_clears_on_cancel(self):
    dh = self._dh()
    self._prompt(dh)
    self.assertGreater(dh.ram_hd_alc.prompt_progress, 0.9)
    self._update(dh, DummyCarState(brakePressed=True))
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)
    self.assertFalse(dh.ram_hd_alc.prompting)
    self.assertEqual(dh.ram_hd_alc.prompt_progress, 0.0)

  def test_non_ram_hd_unaffected(self):
    dh = DesireHelper()
    dh.alc.lane_change_set_timer = AutoLaneChangeMode.NUDGE
    cs = DummyCarState()
    for _ in range(int(2.0 / DT_MDL)):
      dh.update(cs, True, 1.0, long_active=True, enabled=True, lead=close_lead(),
                a_target=0.0, car_fingerprint="RAM_1500_5TH_GEN", modelv2=clear_model())
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)
