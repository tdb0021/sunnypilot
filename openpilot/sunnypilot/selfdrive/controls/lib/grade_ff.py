"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ram HD uphill grade feedforward for LongControl.

On no-lead climbs the planner's e2e accel stays near 0 or negative while the
truck sags below set speed. LongControl is plan accel + a slow PI integrator
and has no grade term, so recovery takes 15-20 s. This module adds

  a_grade = g * sin(pitch)

as a PID feedforward (not through the integrator), uphill only.

Pitch sign, confirmed in this tree:
  calibrated_pose.orientation.pitch is the NED Euler pitch of the car frame
  (PoseCalibrator -> orientationNED[1] -> Measurement.pitch). euler2rot /
  rednose euler_rotate use Ry = [[c, 0, s], [0, 1, 0], [-s, 0, c]], so
  NED_from_device maps device +X (forward) to NED Z = -sin(pitch). NED Z is
  down, so pitch > 0 means the nose is up (uphill) and g*sin(pitch) > 0.
  The same convention is used by nnlc (calibrated_pose.orientation.pitch)
  and by tools/longitudinal_maneuvers (carControl.orientationNED[1]).
  Camera rpyCalib pitch is a different angle (positive = camera down) and
  is not used here.
"""
from __future__ import annotations

import math

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter

# Module-level enable. Scoped further to Chrysler RAM_HD_5TH_GEN with openpilot long.
GRADE_FF_ENABLED = True

G = ACCELERATION_DUE_TO_GRAVITY  # 9.81 m/s^2
PITCH_LP_RC = 1.0                # s, first-order pitch filter
DEADBAND_DEG = 0.7               # deg, ignore smaller climbs (and all descents)
DEADBAND_RAD = math.radians(DEADBAND_DEG)
FF_CAP = 0.8                     # m/s^2, max uphill feedforward
FF_RATE = 0.5                    # m/s^2 per second, ease in and out
MIN_SPEED = 3.0                  # m/s, no grade FF at crawl / standstill
DT_DEFAULT = 0.01                # s, controlsd rate


def ram_hd_grade_ff_enabled(CP) -> bool:
  """True only for this truck with openpilot longitudinal. Other cars stay unchanged."""
  if not GRADE_FF_ENABLED:
    return False
  return bool(getattr(CP, "openpilotLongitudinalControl", False)
              and getattr(CP, "brand", "") == "chrysler"
              and getattr(CP, "carFingerprint", "") == "RAM_HD_5TH_GEN")


def uphill_grade_accel(pitch_rad: float) -> float:
  """g*sin(pitch) after deadband and cap. Downhill and inside the deadband: 0."""
  if not math.isfinite(pitch_rad) or pitch_rad <= DEADBAND_RAD:
    return 0.0
  return float(min(FF_CAP, G * math.sin(pitch_rad)))


class GradeFF:
  """Low-pass, deadband, cap, and rate-limit an uphill-only grade feedforward."""

  def __init__(self, dt: float = DT_DEFAULT):
    self.dt = float(dt)
    self.pitch_filter = FirstOrderFilter(0.0, PITCH_LP_RC, self.dt)
    self.a = 0.0  # last applied feedforward, m/s^2

  def set_dt(self, dt: float) -> None:
    self.dt = float(dt)
    self.pitch_filter.dt = self.dt
    self.pitch_filter.update_alpha(PITCH_LP_RC)

  def reset_filter(self) -> None:
    self.pitch_filter.x = 0.0
    self.pitch_filter.initialized = True

  def reset(self) -> None:
    self.reset_filter()
    self.a = 0.0

  def _ramp(self, target: float) -> float:
    max_step = FF_RATE * self.dt
    if target > self.a:
      self.a = min(target, self.a + max_step)
    else:
      self.a = max(target, self.a - max_step)
    self.a = max(0.0, self.a)
    return self.a

  def update(self, pitch: float | None, *, active: bool, gas_pressed: bool, v_ego: float,
             standstill: bool, pose_valid: bool, disengage: bool = False) -> float:
    """Return the rate-limited uphill feedforward for this control step.

    active: longitudinal control is in the PID state (openpilot long engaged).
    disengage: long control is off; pitch filter is cleared, FF ramps to 0.
    """
    if disengage or not active:
      # Disengage / not in PID: clear pitch history, ease the applied FF back to 0.
      self.reset_filter()
      return self._ramp(0.0)

    pose_ok = bool(pose_valid and pitch is not None and math.isfinite(pitch))
    gated_off = (not pose_ok) or bool(gas_pressed) or bool(standstill) or (v_ego < MIN_SPEED)

    if pose_ok:
      pitch_f = float(self.pitch_filter.update(float(pitch)))
    else:
      pitch_f = float(self.pitch_filter.x)

    target = 0.0 if gated_off else uphill_grade_accel(pitch_f)
    return self._ramp(target)
