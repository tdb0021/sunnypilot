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
* with a lead present nothing changes.

Only the Ram HD with openpilot longitudinal is gated in, so no other platform is affected.
"""
import numpy as np

from opendbc.car.chrysler.values import CAR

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
                        should_stop: bool = False, force_decel: bool = False, fcw: bool = False) -> float:
  if has_lead or should_stop or force_decel or fcw:
    return a_target
  if a_target <= NO_LEAD_HARD_ACCEL:
    return a_target
  return max(a_target, no_lead_min_accel(v_ego, v_cruise))
