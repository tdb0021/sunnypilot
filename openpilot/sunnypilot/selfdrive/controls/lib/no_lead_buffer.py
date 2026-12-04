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
While there is no lead, both plan sources are plain cruise (not a lead, the model/e2e, a curve, a map or a
speed-limit target), no stop is planned, and vEgo is 0 to NO_LEAD_BUFFER over the set speed, the accel PI
integrator (no_lead_buffer_integrator):
* never winds up gas: it may rise only to unwind a decel request, and stops at zero;
* winds up decel only until the output (integrator + a_target) reaches NO_LEAD_PI_FLOOR, which is closed
  throttle at every speed but 0.2 m/s^2 short of the friction-brake entry (BRAKE_ENTER_ACCEL). An integrator
  already below that holds.
So a downgrade creep (truck accelerating past a small cruise decel) still gets closed throttle, but no longer
winds the request into the brake. The plan's own a_target (the feedforward) always passes through, so a planner
request below the floor still brakes.
"""
import numpy as np

from opendbc.car.chrysler.values import CAR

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


def in_no_lead_buffer(v_ego: float, v_cruise: float, has_lead: bool, plan_cruise: bool, plan_sp_cruise: bool,
                      should_stop: bool) -> bool:
  """True when the PI must not wind away from zero: no lead, plain cruise targets, 0 < overspeed <= NO_LEAD_BUFFER."""
  if has_lead or should_stop or not plan_cruise or not plan_sp_cruise:
    return False
  over = v_ego - v_cruise
  return 0.0 < over <= NO_LEAD_BUFFER


# Lowest PI output the no-lead buffer winds to. Closed throttle at every speed (raw torque is at the
# DRAG_WINDOW_FLOOR by -0.42 at 74 mph) and 0.2 m/s^2 above the -0.7 friction-brake entry.
NO_LEAD_PI_FLOOR = -0.5


def no_lead_buffer_integrator(i_prev: float, i_new: float, a_target: float) -> float:
  """Integrator after one PI step inside the no-lead buffer (see the module docstring)."""
  if i_new > i_prev:
    return min(i_new, max(i_prev, 0.0))
  if i_new < i_prev:
    return max(i_new, min(i_prev, NO_LEAD_PI_FLOOR - a_target, 0.0))
  return i_new

