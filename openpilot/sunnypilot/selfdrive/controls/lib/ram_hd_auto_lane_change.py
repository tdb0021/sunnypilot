"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ram HD Phase 1: suggest a left pass around a slower lead, wait for a left
wheel nudge, then let DesireHelper start the lane change. Confirmation stays
required. Road-edge blocking is enforced even when RoadEdgeLaneChangeEnabled
is off.
"""
from types import SimpleNamespace

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.relc import RoadEdgeLaneChangeController

# Match Ram HD planner: COMFORT_BRAKE is 2.0, standard T_FOLLOW is 1.45 s.
COMFORT_BRAKE = 2.0
T_FOLLOW = 1.45

PARAM_NAME = "RamHdAutoLaneChange"
RAM_HD_FINGERPRINT = "RAM_HD_5TH_GEN"

SPEED_ENTER = 65.0 * CV.MPH_TO_MS
SPEED_EXIT = 63.0 * CV.MPH_TO_MS  # 2 mph hysteresis so hovering at 65 does not flicker
CLOSING_LOOKAHEAD_S = 8.0
A_TARGET_MIN = -0.2  # m/s^2; prompt only before the planner starts braking
MIN_CLOSING = 0.5  # m/s
LEAD_PROB_MIN = 0.60
LEAD_DEBOUNCE_S = 0.60
LEAD_JUMP_M = 12.0
LEAD_LOST_S = 1.0
PROMPT_TIMEOUT_S = 15.0
# Vision lead flicker was seen around 95-122 m; debounce + jump reject cover it.


def is_ram_hd(car_fingerprint: str | None) -> bool:
  return car_fingerprint == RAM_HD_FINGERPRINT


def follow_gap(v_ego: float, v_lead: float, t_follow: float | None = None) -> float:
  """Comfort follow gap used as the approach reference.

  T_FOLLOW * v_lead + (v_ego^2 - v_lead^2) / (2 * COMFORT_BRAKE).
  With COMFORT_BRAKE = 2.0 the kinetic term is (v_ego^2 - v_lead^2) / 4.
  """
  t_follow = T_FOLLOW if t_follow is None else t_follow
  kinetic = (v_ego ** 2 - v_lead ** 2) / (2.0 * COMFORT_BRAKE)
  return t_follow * v_lead + max(kinetic, 0.0)


def approach_distance(v_ego: float, v_lead: float, t_follow: float | None = None) -> float:
  closing = max(v_ego - v_lead, 0.0)
  return follow_gap(v_ego, v_lead, t_follow) + CLOSING_LOOKAHEAD_S * closing


class RamHdAutoLaneChangeController:
  def __init__(self):
    self.params = Params()
    self.enabled = True
    self.param_read_counter = 0
    self.speed_ok = False
    self.lead_timer = 0.0
    self.lead_lost_timer = 0.0
    self.prev_d_rel = None
    self.prompting = False
    self.confirmed = False
    self.prompt_timer = 0.0
    self.suppress_lead = False
    self.prompt_started = False  # rising edge for the audible ding
    self.relc = RoadEdgeLaneChangeController()
    self.relc.enabled = True
    self.left_edge_detected = False
    self.read_params()

  def read_params(self) -> None:
    try:
      # Manager writes the default ("1") on startup. Until then, treat unset as enabled.
      self.enabled = bool(self.params.get(PARAM_NAME, return_default=True))
    except Exception:
      self.enabled = True

  def update_params(self) -> None:
    if self.param_read_counter % 50 == 0:
      self.read_params()
    self.param_read_counter += 1

  def reset_prompt(self, suppress: bool) -> None:
    if suppress and self.prompting:
      self.suppress_lead = True
    self.prompting = False
    self.prompt_timer = 0.0
    self.prompt_started = False

  def reset_all(self) -> None:
    self.reset_prompt(suppress=False)
    self.confirmed = False
    self.lead_timer = 0.0
    self.prev_d_rel = None

  def _update_speed_gate(self, v_ego: float) -> bool:
    if self.speed_ok:
      if v_ego < SPEED_EXIT:
        self.speed_ok = False
    elif v_ego >= SPEED_ENTER:
      self.speed_ok = True
    return self.speed_ok

  def _lead_ok(self, lead) -> bool:
    return bool(lead is not None and getattr(lead, "present", False) and
                float(getattr(lead, "modelProb", 0.0)) >= LEAD_PROB_MIN)

  def _update_lead_debounce(self, lead) -> bool:
    if not self._lead_ok(lead):
      self.lead_timer = 0.0
      self.prev_d_rel = None
      self.lead_lost_timer += DT_MDL
      if self.lead_lost_timer >= LEAD_LOST_S:
        self.suppress_lead = False
      return False

    self.lead_lost_timer = 0.0
    d_rel = float(lead.dRel)
    if self.prev_d_rel is not None and abs(d_rel - self.prev_d_rel) > LEAD_JUMP_M:
      self.lead_timer = 0.0
    self.prev_d_rel = d_rel
    self.lead_timer += DT_MDL
    return self.lead_timer >= LEAD_DEBOUNCE_S

  def _update_road_edge(self, modelv2, v_ego: float) -> bool:
    # Always evaluate road edges for auto prompts, even when the UI toggle is off.
    self.relc.enabled = True
    if modelv2 is None:
      self.left_edge_detected = False
      return False
    self.relc.update(modelv2.roadEdgeStds, modelv2.laneLineProbs, v_ego, modelv2.roadEdges, force=True)
    self.left_edge_detected = bool(self.relc.left_edge_detected)
    return self.left_edge_detected

  def _approach_trigger(self, v_ego: float, lead, a_target: float) -> bool:
    if not self._lead_ok(lead):
      return False
    v_lead = float(lead.vLead)
    d_rel = float(lead.dRel)
    closing = v_ego - v_lead
    if closing < MIN_CLOSING:
      return False
    if a_target <= A_TARGET_MIN:
      return False
    return d_rel <= approach_distance(v_ego, v_lead)

  def _engaged(self, lat_active: bool, long_active: bool, enabled: bool) -> bool:
    return bool(enabled and lat_active and long_active)

  def _base_gates(self, CS, lat_active: bool, long_active: bool, enabled: bool, allow_steer: bool = False) -> bool:
    if not self._engaged(lat_active, long_active, enabled):
      return False
    if CS.brakePressed:
      return False
    # A left nudge is the confirmation, so steeringPressed is allowed while prompting.
    if CS.steeringPressed and not allow_steer:
      return False
    if CS.leftBlinker or CS.rightBlinker:
      return False
    if CS.leftBlindspot:
      return False
    return True

  def update(self, CS, lat_active: bool, long_active: bool, enabled: bool, lead, a_target: float,
             modelv2=None, lane_change_busy: bool = False) -> None:
    self.update_params()
    self.prompt_started = False
    left_edge = self._update_road_edge(modelv2, CS.vEgo)
    speed_ok = self._update_speed_gate(CS.vEgo)
    lead_stable = self._update_lead_debounce(lead)

    if self.confirmed:
      if (not enabled or not lat_active or not long_active or CS.brakePressed or
          CS.rightBlinker or not speed_ok):
        self.confirmed = False
      return

    if self.prompting:
      self.prompt_timer += DT_MDL
      cancel = (
        not self.enabled or not speed_ok or
        not self._base_gates(CS, lat_active, long_active, enabled, allow_steer=True) or
        left_edge or not lead_stable or not self._lead_ok(lead) or
        (self._lead_ok(lead) and (CS.vEgo - float(lead.vLead)) < MIN_CLOSING) or
        self.prompt_timer >= PROMPT_TIMEOUT_S or
        (CS.steeringPressed and CS.steeringTorque < 0)
      )
      if cancel:
        self.reset_prompt(suppress=True)
      return

    if not self.enabled or lane_change_busy or not speed_ok:
      return
    if not self._base_gates(CS, lat_active, long_active, enabled):
      return
    if left_edge or self.suppress_lead or not lead_stable:
      return
    if not self._approach_trigger(CS.vEgo, lead, a_target):
      return

    self.prompting = True
    self.prompt_timer = 0.0
    self.prompt_started = True

  def confirm(self) -> None:
    self.prompting = False
    self.prompt_timer = 0.0
    self.confirmed = True
    self.suppress_lead = True

  def decline(self) -> None:
    self.reset_prompt(suppress=True)
    self.confirmed = False

  @property
  def prompt_progress(self) -> float:
    """1.0 at prompt start, draining to 0.0 at the 15 s timeout. 0.0 when idle."""
    if not self.prompting:
      return 0.0
    return float(max(0.0, min(1.0, 1.0 - self.prompt_timer / PROMPT_TIMEOUT_S)))


def dummy_lead(present=True, d_rel=80.0, v_lead=24.0, model_prob=0.99):
  return SimpleNamespace(present=present, dRel=d_rel, vLead=v_lead, modelProb=model_prob)
