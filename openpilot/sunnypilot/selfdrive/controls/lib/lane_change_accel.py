"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ram HD longitudinal: pick up speed during an openpilot lane change.

On the logged passing lane changes the old-lane lead kept capping the plan (the lead MPC) for about 3 s after
openpilot had started steering into the other lane, while the model's own plan already asked for +0.5 to +0.7 m/s^2.
The truck only gained 1 to 3 mph over the whole change.

While openpilot is steering a lane change (laneChangeStarting) the planner also solves a second copy of the lead MPC
in which the current lead (radarState.leadOne, the old-lane car) is left out. The lead the model expects to be
following in 2 s (radarState.leadTwo = modelV2.leadsV3[1], the target-lane car once the change is under way) stays
in it. That plan, the plain-cruise rule (never above the set speed) and the model's own accel (e2e) are min'd as
usual, capped at LC_ACCEL_MAX and ramped up at no more than LC_JERK_MAX from the previous output. e2e stays in the
min: this never overrides the model. The result is used only when it is higher than the normal output, so it can
only ever lift the normal plan, never lower it.

It stops for the rest of that lane change (back to the normal plan at once) when:
* the lane change state leaves laneChangeStarting (finished, or the desire helper went back to off/pre);
* the blind-spot monitor on the target side turns on;
* the driver cancels: the other blinker comes on, or the wheel is pushed away from the target lane;
* openpilot stops steering, long control is off (cancel, brake, gas override), forceDecel, FCW, or a stop is planned;
* the old lead is too close (old_lead_too_close).
Other cars, and the Ram HD without openpilot long, never create this object.
"""
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

LC_ACCEL_MAX = 0.9   # m/s^2, highest accel this may ask for (highway pickup; e2e stays in the min, so the model can still hold it back)
LC_JERK_MAX = 0.75   # m/s^3, how fast it may raise the request above the previous output (0 to 0.9 in 1.2 s)

# Old-lead safety net: keep following the old lead if, within the next LC_CLEAR_T seconds, assuming the truck
# accelerates at the full LC_ACCEL_MAX and the lead keeps its current braking (lead acceleration is ignored), the gap
# would drop below LC_MIN_GAP_T of following at the current speed (at least LC_MIN_GAP_M). LC_CLEAR_T is the part of
# a ~5 s lane change during which the truck is still partly behind the old lead.
LC_CLEAR_T = 3.0     # s
LC_MIN_GAP_T = 1.0   # s, time gap (standard follow is 1.45 s)
LC_MIN_GAP_M = 10.0  # m
_GAP_T = np.arange(0.0, LC_CLEAR_T + 1e-6, 0.25)

# LongitudinalMpc.update reads radarState.leadOne.modelProb (crash counter), so the stand-in carries it
_NO_LEAD = SimpleNamespace(present=False, modelProb=0.0)


def old_lead_too_close(lead, v_ego: float) -> bool:
  if not lead.present:
    return False
  a_lead = min(float(lead.aLeadK), 0.0)
  gap = lead.dRel + (lead.vLead - v_ego) * _GAP_T + 0.5 * (a_lead - LC_ACCEL_MAX) * _GAP_T ** 2
  return bool(np.min(gap) < max(LC_MIN_GAP_M, LC_MIN_GAP_T * v_ego))


def target_side_blocked(CS, direction) -> bool:
  return bool((direction == LaneChangeDirection.left and CS.leftBlindspot) or
              (direction == LaneChangeDirection.right and CS.rightBlindspot))


def driver_cancelled(CS, direction) -> bool:
  """The other blinker, or the wheel pushed away from the target lane (steeringTorque > 0 is left).
  The target-side blinker going off is not a cancel: on the logged lane changes it went off about 2 s into the
  change (stalk released) while openpilot kept steering it through."""
  if direction == LaneChangeDirection.left:
    return bool(CS.rightBlinker or (CS.steeringPressed and CS.steeringTorque < 0))
  if direction == LaneChangeDirection.right:
    return bool(CS.leftBlinker or (CS.steeringPressed and CS.steeringTorque > 0))
  return True


def warm_start(dst, src) -> None:
  """Start the lane-change MPC from the normal MPC's current solution."""
  dst.x_sol = np.copy(src.x_sol)
  dst.a_prev = np.copy(src.a_prev)
  for i in range(len(src.x_sol)):
    dst.solver.set(i, 'x', src.x_sol[i])


class LaneChangeAccel:
  def __init__(self, mpc, dt: float = DT_MDL):
    self.mpc = mpc       # a second LongitudinalMpc, only solved while this is lifting
    self.dt = dt
    self.blocked = False  # latched for the rest of the current lane change
    self.active = False   # the lane-change plan was solved this cycle

  def update(self, sm, v_ego: float, reset_state: bool, prev_accel_constraint: bool, main_mpc, v_cur: float,
             a_prev: float, a_normal: float, source_normal, a_cruise: float, a_e2e: float, should_stop: bool,
             fcw: bool, plan_accel) -> tuple:
    """Returns (a_target, source). plan_accel(mpc) turns an MPC solution into an accel the same way the planner does."""
    meta = sm['modelV2'].meta
    CS = sm['carState']
    direction = meta.laneChangeDirection
    in_lane_change = meta.laneChangeState == LaneChangeState.laneChangeStarting and direction != LaneChangeDirection.none
    was_active = self.active
    self.active = False

    if not in_lane_change:
      self.blocked = False
      return a_normal, source_normal

    lead = sm['radarState'].leadOne
    if (reset_state or not sm['carControl'].latActive or target_side_blocked(CS, direction) or
        driver_cancelled(CS, direction) or sm['controlsState'].forceDecel or fcw or should_stop or
        old_lead_too_close(lead, v_ego)):
      self.blocked = True
    if self.blocked or not lead.present:
      return a_normal, source_normal

    personality = sm['selfdriveState'].personality
    if not was_active:
      warm_start(self.mpc, main_mpc)
    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    self.mpc.set_cur_state(v_cur, a_prev)
    self.mpc.update(sm['modelV2'], SimpleNamespace(leadOne=_NO_LEAD, leadTwo=sm['radarState'].leadTwo),
                    personality=personality)
    self.active = True

    a_lc, source = min([(plan_accel(self.mpc), self.mpc.source),
                        (a_cruise, log.LongitudinalPlan.LongitudinalPlanSource.cruise),
                        (a_e2e, log.LongitudinalPlan.LongitudinalPlanSource.e2e)], key=lambda c: c[0])
    a_lc = min(a_lc, LC_ACCEL_MAX, a_prev + LC_JERK_MAX * self.dt)
    if a_lc > a_normal:
      return a_lc, source
    return a_normal, source_normal
