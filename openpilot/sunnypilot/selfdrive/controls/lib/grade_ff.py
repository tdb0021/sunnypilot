"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ram HD uphill grade feedforward for LongControl.

On no-lead climbs the planner's e2e accel stays near 0 or negative while the
truck sags below set speed. LongControl is plan accel + a slow PI integrator
and has no grade term, so recovery takes 15-20 s. This module adds

  a_grade = g * sin(pitch_corr)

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

v2: a learned pitch offset (flat-road bias) is subtracted before shaping.
The offset is process-lifetime state and is not cleared on disengage.
"""
from __future__ import annotations

import math

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY, CV
from openpilot.common.filter_simple import FirstOrderFilter

# Module-level enable. Scoped further to Chrysler RAM_HD_5TH_GEN with openpilot long.
GRADE_FF_ENABLED = True

G = ACCELERATION_DUE_TO_GRAVITY  # 9.81 m/s^2
PITCH_LP_RC = 1.0                # s, first-order pitch filter
DEADBAND_DEG = 1.0               # deg, ignore smaller climbs (and all descents)
DEADBAND_RAD = math.radians(DEADBAND_DEG)
FF_CAP = 0.8                     # m/s^2, max uphill feedforward
FF_RATE = 0.5                    # m/s^2 per second, ease in and out
MIN_SPEED = 3.0                  # m/s, no grade FF at crawl / standstill
DT_DEFAULT = 0.01                # s, controlsd rate

# Learned pitch offset (degrees). Updated only on quiet straight flat-enough driving.
OFFSET_CLIP_DEG = 3.0
LEARN_A_EGO = 0.3                # m/s^2
LEARN_V_EGO = 15.0               # m/s
LEARN_STEER_DEG = 10.0
LEARN_TAU_S = 120.0              # s, slow average after the first 120 s of learning

LEAD_GATE_S = 4.0                # s, lead closer than this time gap zeros the FF
SET_SPEED_FADE_MPH = 1.0         # mph, FF fades from 1 at v_cruise-1 mph to 0 at v_cruise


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


def set_speed_fade(v_ego: float, v_cruise: float | None) -> float:
  """1 below (v_cruise - 1 mph), linear to 0 at v_cruise and above. No fade if v_cruise is missing."""
  if v_cruise is None or not math.isfinite(v_cruise) or not math.isfinite(v_ego):
    return 1.0
  band = SET_SPEED_FADE_MPH * CV.MPH_TO_MS
  if v_ego >= v_cruise:
    return 0.0
  if v_ego <= v_cruise - band:
    return 1.0
  return float((v_cruise - v_ego) / band)


def close_lead_gate(lead_present: bool, lead_d_rel: float, v_ego: float) -> bool:
  """True when a present lead is closer than LEAD_GATE_S seconds."""
  if not lead_present or not math.isfinite(lead_d_rel) or not math.isfinite(v_ego):
    return False
  return bool(lead_d_rel < LEAD_GATE_S * max(v_ego, 0.0))


class GradeFF:
  """Learned pitch offset, then low-pass, deadband, cap, fade, and rate-limit."""

  def __init__(self, dt: float = DT_DEFAULT):
    self.dt = float(dt)
    self.pitch_filter = FirstOrderFilter(0.0, PITCH_LP_RC, self.dt)
    self.a = 0.0  # last applied feedforward, m/s^2
    # Process-lifetime offset state. Not cleared by reset_filter / disengage.
    self.offset_deg = 0.0
    self.learned_time = 0.0
    self.last_gate = "init"
    self.last_pitch_corr = 0.0

  def set_dt(self, dt: float) -> None:
    self.dt = float(dt)
    self.pitch_filter.dt = self.dt
    self.pitch_filter.update_alpha(PITCH_LP_RC)

  def reset_filter(self) -> None:
    self.pitch_filter.x = 0.0
    self.pitch_filter.initialized = True

  def reset(self) -> None:
    # Full reset is for tests. On-car disengage uses reset_filter only.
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

  def learn_offset(self, pitch: float | None, *, pose_valid: bool, a_ego: float | None,
                   v_ego: float, brake_pressed: bool, gas_pressed: bool,
                   steering_angle_deg: float | None) -> None:
    """Update the flat-road pitch offset. Runs engaged or not. Does not reset on disengage."""
    if (not pose_valid or pitch is None or not math.isfinite(pitch) or
        a_ego is None or steering_angle_deg is None or
        not math.isfinite(a_ego) or not math.isfinite(v_ego) or not math.isfinite(steering_angle_deg)):
      return
    if not (abs(a_ego) < LEARN_A_EGO and v_ego > LEARN_V_EGO and
            not brake_pressed and not gas_pressed and abs(steering_angle_deg) < LEARN_STEER_DEG):
      return
    self.learned_time += self.dt
    if self.learned_time < LEARN_TAU_S:
      alpha = self.dt / max(self.learned_time, self.dt)
    else:
      alpha = self.dt / (LEARN_TAU_S + self.dt)
    pitch_deg = math.degrees(float(pitch))
    self.offset_deg = float(min(OFFSET_CLIP_DEG, max(-OFFSET_CLIP_DEG,
                                                     self.offset_deg + alpha * (pitch_deg - self.offset_deg))))

  def update(self, pitch: float | None, *, active: bool, gas_pressed: bool, v_ego: float,
             standstill: bool, pose_valid: bool, disengage: bool = False,
             a_ego: float | None = None, brake_pressed: bool = False,
             steering_angle_deg: float | None = None, v_cruise: float | None = None,
             lead_gate: bool = False, radar_ok: bool = True) -> float:
    """Return the rate-limited uphill feedforward for this control step.

    Learning always runs when pose and CS conditions allow, including while
    disengaged. Disengage clears the pitch filter and ramps the applied FF to 0;
    the learned offset is kept.
    """
    pose_ok = bool(pose_valid and pitch is not None and math.isfinite(pitch))
    self.learn_offset(pitch if pose_ok else None, pose_valid=pose_ok, a_ego=a_ego, v_ego=v_ego,
                      brake_pressed=brake_pressed, gas_pressed=gas_pressed,
                      steering_angle_deg=steering_angle_deg)

    if disengage or not active:
      self.reset_filter()
      self.last_gate = "disengage" if disengage or not active else "inactive"
      self.last_pitch_corr = 0.0
      return self._ramp(0.0)

    if not radar_ok:
      self.last_gate = "radar_stale"
      return self._ramp(0.0)

    if lead_gate:
      self.last_gate = "lead"
      # Keep filtering corrected pitch so the FF is ready when the lead opens.
      if pose_ok:
        pitch_corr = float(pitch) - math.radians(self.offset_deg)
        self.last_pitch_corr = pitch_corr
        self.pitch_filter.update(pitch_corr)
      return self._ramp(0.0)

    gated_off = (not pose_ok) or bool(gas_pressed) or bool(standstill) or (v_ego < MIN_SPEED)
    if pose_ok:
      pitch_corr = float(pitch) - math.radians(self.offset_deg)
      self.last_pitch_corr = pitch_corr
      pitch_f = float(self.pitch_filter.update(pitch_corr))
    else:
      pitch_f = float(self.pitch_filter.x)
      self.last_pitch_corr = pitch_f

    if gated_off:
      if not pose_ok:
        self.last_gate = "pose"
      elif gas_pressed:
        self.last_gate = "gas"
      elif standstill or v_ego < MIN_SPEED:
        self.last_gate = "speed"
      else:
        self.last_gate = "gated"
      return self._ramp(0.0)

    fade = set_speed_fade(v_ego, v_cruise)
    target = uphill_grade_accel(pitch_f) * fade
    if fade <= 0.0:
      self.last_gate = "set_speed"
    elif target <= 0.0:
      self.last_gate = "deadband"
    else:
      self.last_gate = "ok"
    return self._ramp(target)
