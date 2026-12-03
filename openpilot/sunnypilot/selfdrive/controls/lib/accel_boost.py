"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD

ACCEL_BOOST_MIN_SPEED = 1.0
ACCEL_BOOST_MAX = (0.4, 0.25, 0.1)  # aggressive, standard, relaxed, m/s^2
ACCEL_BOOST_BUILD, ACCEL_BOOST_RELEASE = 0.2, 1.0  # m/s^3
BRAKE_PROB = (0.1, 0.3)  # the model's brake press in 4 s: it wants to slow
GAS_PROB = (0.6, 0.8)  # predicts a human gas press at this hypothesis at about 23%
CURVE_LAT_ACCEL = (1.5, 2.5)
LEAD_SPEED_DELTA = (-0.5, 0.5)  # vEgo - vLead in m/s: full boost below the first, none above the second
# Ram HD (vision-only leads): the reported far-lead speed reads low and the error grows with range (route 36, Dec 2:
# median -1.9 mph at 60-76 m, -3 to -4.5 mph beyond 90 m, which is more than the +-0.5 m/s gate above). So the "lead is
# slower than us" side of the gate ignores up to this much closing speed, fading in with distance:
# 0 m/s at 55 m or less (identical to every other car there), 3.5 m/s at 76 m (250 ft), 4.5 m/s at 100 m or more.
FAR_LEAD_DEADBAND_D = (55.0, 76.0, 100.0)  # leadOne.dRel, m
FAR_LEAD_DEADBAND = (0.0, 3.5, 4.5)  # m/s of vEgo - vLead ignored


def get_boost_max(personality=log.LongitudinalPersonality.standard):
  if personality == log.LongitudinalPersonality.relaxed:
    return ACCEL_BOOST_MAX[2]
  elif personality == log.LongitudinalPersonality.standard:
    return ACCEL_BOOST_MAX[1]
  elif personality == log.LongitudinalPersonality.aggressive:
    return ACCEL_BOOST_MAX[0]
  else:
    raise NotImplementedError("Longitudinal personality not supported")


def lead_speed_delta(v_ego: float, v_lead: float, d_rel: float, far_lead_deadband: bool = False) -> float:
  """vEgo - vLead for the lead gate. With far_lead_deadband (Ram HD only) a lead that reads slower than us has the
  distance-scaled deadband taken off, never past 0: a lead that reads our speed or faster, any lead inside 55 m, and a
  much slower or stopped lead (closing speed well over the deadband) are not helped past what the reading says."""
  delta = v_ego - v_lead
  if far_lead_deadband and delta > 0.0:
    delta = max(delta - float(np.interp(d_rel, FAR_LEAD_DEADBAND_D, FAR_LEAD_DEADBAND)), 0.0)
  return delta


class AccelBoostSP:
  def __init__(self, far_lead_deadband: bool = False):
    self.far_lead_deadband = far_lead_deadband  # Ram HD with openpilot long only (is_ram_hd_long), set by the planner
    self.lead_v_eff = None  # Ram HD + aggressive (FollowGapConfirm): lead speed for the gate instead of leadOne.vLead; None = reported
    self.params = Params()
    self.frame = -1
    self.enabled = False
    self.boost = 0.0
    self.total_boost = 0.0

  def update_params(self):
    self.frame += 1
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) != 0:
      return False
    enabled = self.params.get_bool("AccelBoostSP")
    if enabled == self.enabled:
      return False
    self.enabled = enabled
    self.boost = self.total_boost = 0.0
    return True

  def update(self, sm, output_a_target_e2e, output_a_target_mpc, a_cruise):
    model = sm['modelV2']
    brake_probs = model.meta.disengagePredictions.brakePressProbs
    gas_probs = model.meta.disengagePredictions.gasPressProbs
    if not sm['selfdriveState'].enabled or len(brake_probs) < 2 or len(gas_probs) < 2:
      self.boost = self.total_boost = 0.0
      return output_a_target_e2e

    want = max(float(np.interp(brake_probs[1], BRAKE_PROB, [1.0, 0.0])), float(np.interp(gas_probs[1], GAS_PROB, [0.0, 1.0])))
    want = 0.0 if model.action.shouldStop else want
    want *= float(np.interp(abs(model.action.desiredCurvature) * sm['carState'].vEgo ** 2, CURVE_LAT_ACCEL, [1.0, 0.0]))
    lead = sm['radarState'].leadOne
    if lead.present:
      # No boost once we are at or above the lead's speed: it would only close the gap.
      v_lead = lead.vLead if self.lead_v_eff is None else self.lead_v_eff
      delta = lead_speed_delta(sm['carState'].vEgo, v_lead, lead.dRel, self.far_lead_deadband)
      want *= float(np.interp(delta, LEAD_SPEED_DELTA, [1.0, 0.0]))
    target = want * get_boost_max(sm['selfdriveState'].personality)
    self.boost = float(np.clip(target, self.boost - ACCEL_BOOST_RELEASE * DT_MDL, self.boost + ACCEL_BOOST_BUILD * DT_MDL))
    speed_scale = np.interp(sm['carState'].vEgo, [ACCEL_BOOST_MIN_SPEED, 2 * ACCEL_BOOST_MIN_SPEED], [0.0, 1.0])
    self.total_boost = self.boost * speed_scale * np.interp(output_a_target_e2e, [-0.7, -0.2, 5.0], [0.0, 1.0, 1.0], right=0.0)
    return output_a_target_e2e + self.total_boost
