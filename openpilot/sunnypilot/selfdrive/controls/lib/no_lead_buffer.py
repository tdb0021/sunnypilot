"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ram HD longitudinal: no-lead overspeed buffer.

With no lead the planner used to start braking the moment vEgo crossed the set speed (downhills, a set
speed change, a slower road). On the Ram HD that meant a friction brake for a 1 mph overshoot, then a
long brake because it only released near 0 m/s^2. With no lead:

* up to NO_LEAD_BUFFER (3 mph) over the set speed, the planner asks for no more than coast-level decel
  (NO_LEAD_COAST_ACCEL), which the controller serves with engine torque only (no friction brake);
* above that, the decel limit ramps from the coast level to NO_LEAD_OVERSPEED_ACCEL (-0.8 m/s^2) over
  NO_LEAD_RAMP m/s of overspeed, so braking stays gentle and continuous;
* requests at or below NO_LEAD_HARD_ACCEL (-1.5 m/s^2) are left alone, as are should_stop, forceDecel
  and FCW, so a real stop or a hazard is never softened;
* with a lead present nothing changes, and neither does a plan sourced from the model/e2e (a red-light stop
  eases through -1.5 and must not be flattened to coast): the floor is for plain set-speed tracking only.

Speed controller (controlsd/LongControl): inside the buffer the set-speed error is treated as on target.
While there is no lead, the speed-limit/curve/map target is not active (longitudinalPlanSP is cruise), no stop is
planned, and vEgo is within NO_LEAD_BUFFER (3 mph) of the set speed, OVER OR UNDER, and whatever the plan source
(cruise or model/e2e: with no lead the e2e plan is the min of the candidates most of the time, Chronos), the accel
PI integrator (no_lead_buffer_integrator):
* never winds up gas OVER the set speed: it may rise only to unwind a decel request, and stops at zero. Under the
  set speed (inside the buffer) gas wind-up is unchanged from before (hills, headwind: NO_LEAD_UNDER_GAS_WINDUP);
* keeps integrator + plan target at or above NO_LEAD_PI_FLOOR (closed throttle at every speed, 0.2 m/s^2 short of the
  friction-brake entry BRAKE_ENTER_ACCEL) while the plan target itself is above that. An integrator already below
  it (wound up outside the buffer) is pulled back to it at once. A plan target at or below the floor passes through.
So a downgrade creep or a long approach to the set speed still gets closed throttle, but never winds the request
into the brake. The plan's own a_target (the feedforward) always passes through.
"""
import numpy as np

from opendbc.car.chrysler.values import CAR, CarControllerParams

# Plain-cruise set-speed error (longitudinal_planner.get_cruise_accel): the Ram HD uses vEgo through a first-order
# filter with this time constant (s) instead of raw vEgo. At highway speed raw vEgo carries a ~1.2 Hz driveline /
# wheel-speed ripple (~0.05 mph rms at 77 mph); fed straight into (set speed - vEgo) it becomes a ~1.2 Hz accel and
# torque ripple (~19 Nm rms at 77 mph) that the truck answers, so cruise at a steady set speed hunts. 0.3 s halves
# that torque ripple (route 21 replay). Trade-off: ~0.3 s more lag on the set-speed error, so a set-speed bump
# overshoots a little more (still well inside NO_LEAD_BUFFER). Re-initialised to vEgo whenever long control is off
# (engage, gas override, cancel). Not applied to the lead/MPC, model/e2e, stopping or buffer logic.
CRUISE_V_EGO_RC = 0.3

NO_LEAD_BUFFER = 1.34           # m/s, 3 mph over the set speed before any real braking
# Closed-throttle decel measured on this truck is about -0.33 m/s^2. -0.25 sits above the controller's
# brake exit threshold (BRAKE_EXIT_ACCEL = -0.3), so a brake started above the buffer is released once
# vEgo is back inside it.
NO_LEAD_COAST_ACCEL = -0.25     # m/s^2 floor inside the buffer
NO_LEAD_OVERSPEED_ACCEL = -0.8  # m/s^2 floor at NO_LEAD_RAMP above the buffer. Just past the -0.7 friction threshold.
NO_LEAD_RAMP = 1.0              # m/s over the buffer to go from NO_LEAD_COAST_ACCEL to NO_LEAD_OVERSPEED_ACCEL
NO_LEAD_HARD_ACCEL = -1.5       # m/s^2. At or below this the request is a real stop or hazard, pass it through


def is_ram_hd_long(CP) -> bool:
  return bool(CP.openpilotLongitudinalControl and CP.brand == "chrysler" and CP.carFingerprint == CAR.RAM_HD_5TH_GEN)


def no_lead_min_accel(v_ego: float, v_cruise: float) -> float:
  """Lowest accel the planner may ask for with no lead at this speed over the set speed."""
  over = v_ego - (v_cruise + NO_LEAD_BUFFER)
  return float(np.interp(over, [0.0, NO_LEAD_RAMP], [NO_LEAD_COAST_ACCEL, NO_LEAD_OVERSPEED_ACCEL]))


def limit_no_lead_decel(a_target: float, v_ego: float, v_cruise: float, has_lead: bool,
                        should_stop: bool = False, force_decel: bool = False, fcw: bool = False,
                        plan_cruise: bool = True) -> float:
  # plan_cruise: the plan's source is plain cruise (set-speed tracking). A model/e2e (or lead) decel is the model's
  # own request, e.g. a red-light stop easing through -1.5, so it is never floored.
  if has_lead or should_stop or force_decel or fcw or not plan_cruise:
    return a_target
  if a_target <= NO_LEAD_HARD_ACCEL:
    return a_target
  return max(a_target, no_lead_min_accel(v_ego, v_cruise))


# True: inside the buffer UNDER the set speed the PI may still wind up gas (hills, headwind), as before the buffer
# fix. False: the buffer would be symmetric and never wind gas on either side. Ram HD ships True.
NO_LEAD_UNDER_GAS_WINDUP = True


def in_no_lead_buffer(v_ego: float, v_cruise: float, has_lead: bool, plan_cruise: bool, plan_sp_cruise: bool,
                      should_stop: bool) -> bool:
  """True when no lead and vEgo is within NO_LEAD_BUFFER (3 mph) of the set speed, over OR under, whatever the plan
  source (cruise or model/e2e). Not for a curve/map/speed-limit target (plan_sp_cruise) or a planned stop.
  plan_cruise is kept for call compatibility and no longer gates: with no lead the e2e plan is the min of the
  candidates most of the time (Chronos), and it must not switch the buffer off."""
  if has_lead or should_stop or not plan_sp_cruise:
    return False
  return abs(v_ego - v_cruise) <= NO_LEAD_BUFFER


def buffer_gas_windup_ok(v_ego: float, v_cruise: float) -> bool:
  return NO_LEAD_UNDER_GAS_WINDUP and v_ego <= v_cruise


# Lowest PI output the no-lead buffer winds to. Closed throttle at every speed (raw torque is at the
# DRAG_WINDOW_FLOOR by -0.42 at 74 mph) and 0.2 m/s^2 above the -0.7 friction-brake entry.
NO_LEAD_PI_FLOOR = -0.5


def no_lead_buffer_integrator(i_prev: float, i_new: float, a_target: float, gas_windup_ok: bool = False) -> float:
  """Integrator after one PI step inside the no-lead buffer (see the module docstring).

  * gas: may rise only to unwind a decel request and stops at zero (unless gas_windup_ok, under the set speed);
  * decel: while the plan itself is above NO_LEAD_PI_FLOOR the integrator is kept at or above
    NO_LEAD_PI_FLOOR - a_target, so integrator + plan never goes below the floor. An integrator that is already
    below that (wound up outside the buffer) is pulled back up to it at once, not held;
  * a plan request at or below the floor passes through as before (no further decel wind-up, nothing pulled)."""
  if i_new > i_prev and not gas_windup_ok:
    i_new = min(i_new, max(i_prev, 0.0))
  if a_target > NO_LEAD_PI_FLOOR:
    return max(i_new, NO_LEAD_PI_FLOOR - a_target)
  if i_new < i_prev:
    return max(i_new, min(i_prev, 0.0))
  return i_new


# No-lead overspeed (above the buffer). With no lead, no planned stop, no curve/map/speed-limit target and no FCW, more
# than NO_LEAD_BUFFER over the set speed the controller aims for a mild measured decel instead of chasing the set speed:
# * the PI tracks aEgo to no_lead_overspeed_ref (-0.15 m/s^2 just over the buffer, -0.25 at +1 m/s, -0.8 at +3 m/s for
#   a big set-speed drop), with the plan's own a_target kept if it asks for less decel;
# * anti-windup: the PI never winds below NO_LEAD_OVS_PI_MIN, just past the friction-brake entry, so nothing is stored
#   to unload when the truck crosses back into the buffer;
# * once the request has reached BRAKE_ENTER_ACCEL the carcontroller is in brake mode, where DAS_3 ACC_DECEL is a measured
#   decel target (the ESP closes the loop on aEgo: 57 brake episodes, aEgo = 1.00 * request - 0.09). From then the request
#   is the decel we want, min(ref, NO_LEAD_OVS_BRAKE_HOLD), not the PI's powertrain number, until the set speed
#   (NO_LEAD_OVS_RELEASE), where it hands back at BRAKE_EXIT_ACCEL with no stored integrator.
# The enter/exit thresholds are unchanged; NO_LEAD_OVS_BRAKE_HOLD sits just under BRAKE_EXIT_ACCEL so brake mode holds.
NO_LEAD_OVS_REF_BP = [0.0, 1.0, 3.0]        # m/s over (set speed + NO_LEAD_BUFFER)
NO_LEAD_OVS_REF_V = [-0.15, -0.25, -0.8]    # m/s^2
NO_LEAD_OVS_PI_MIN = CarControllerParams.BRAKE_ENTER_ACCEL - 0.05       # -0.75
NO_LEAD_OVS_BRAKE_HOLD = CarControllerParams.BRAKE_EXIT_ACCEL - 0.02    # -0.32
NO_LEAD_OVS_RELEASE = 0.0                   # m/s over the set speed
# PI request slew (m/s^3) while in the buffer or the overspeed zone (no lead only), so a hand-over between the two
# (the +0.24 step at 12:14:56.6 on route 4d) is a ramp. Not applied to the brake hold value or with a lead.
NO_LEAD_SLEW = 0.5


def in_no_lead_overspeed(v_ego: float, v_cruise: float, has_lead: bool, plan_sp_cruise: bool, should_stop: bool,
                         fcw: bool, a_target: float) -> bool:
  if has_lead or should_stop or fcw or not plan_sp_cruise or a_target <= NO_LEAD_HARD_ACCEL:
    return False
  return v_ego - v_cruise > NO_LEAD_BUFFER


def no_lead_overspeed_ref(v_ego: float, v_cruise: float) -> float:
  return float(np.interp(v_ego - (v_cruise + NO_LEAD_BUFFER), NO_LEAD_OVS_REF_BP, NO_LEAD_OVS_REF_V))


# A far lead that is not braking and not closing, while the plan is still plain cruise, is ignored by the
# no-lead buffer, the PI floor, and the overspeed drag rule. It has to stay true for IRRELEVANT_LEAD_ENTER_S
# before it counts, and any miss (a lead plan, braking, closing, or a closer gap) drops it at once.
IRRELEVANT_LEAD_GAP_S = 2.0          # s, dRel / vEgo must be greater than this
IRRELEVANT_LEAD_A_MIN = -0.3         # m/s^2, aLeadK must be above this
IRRELEVANT_LEAD_VREL_MIN = -0.5      # m/s, vRel (lead - ego) must be at least this
IRRELEVANT_LEAD_ENTER_S = 1.0        # s the conditions must hold before the gate opens
IRRELEVANT_LEAD_MIN_V = 0.5          # m/s, below this the time gap is not used


def irrelevant_lead_now(present: bool, d_rel: float, v_ego: float, v_rel: float, a_lead: float, plan_cruise: bool) -> bool:
  """True this frame, before the enter timer. plan_cruise is the longitudinal and sunnypilot targets both being cruise."""
  if not present or not plan_cruise or v_ego <= IRRELEVANT_LEAD_MIN_V:
    return False
  return (d_rel / v_ego > IRRELEVANT_LEAD_GAP_S and a_lead > IRRELEVANT_LEAD_A_MIN and
          v_rel >= IRRELEVANT_LEAD_VREL_MIN)


class IrrelevantLeadGate:
  """Opens after the conditions hold for IRRELEVANT_LEAD_ENTER_S. Any failed frame closes it immediately."""

  def __init__(self):
    self.active = False
    self._held = 0.0

  def update(self, dt: float, present: bool, d_rel: float, v_ego: float, v_rel: float, a_lead: float,
             plan_cruise: bool) -> bool:
    if not irrelevant_lead_now(present, d_rel, v_ego, v_rel, a_lead, plan_cruise):
      self._held = 0.0
      self.active = False
    else:
      self._held += dt
      if self._held >= IRRELEVANT_LEAD_ENTER_S:
        self.active = True
    return self.active
