"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from enum import Enum


# UI thresholds aligned with Ram HD friction-brake enter/exit (-0.7 / -0.3 m/s^2).
BRAKE_ENTER_ACCEL = -0.7  # m/s^2
BRAKE_EXIT_ACCEL = -0.3   # m/s^2
GAS_ACCEL = 0.05          # m/s^2
DRAG_ACCEL = -0.05        # m/s^2


class LongAccelDotMode(Enum):
  NEUTRAL = "neutral"
  GAS = "gas"
  DRAG = "drag"
  BRAKE = "brake"


class LongAccelDotState:
  """Hysteresis state for the onroad longitudinal accel/brake HUD dot."""

  def __init__(self):
    self.brake_latched: bool = False
    self.mode: LongAccelDotMode = LongAccelDotMode.NEUTRAL

  def reset(self) -> LongAccelDotMode:
    self.brake_latched = False
    self.mode = LongAccelDotMode.NEUTRAL
    return self.mode

  def update(self, *, ready: bool, long_active: bool, gas_pressed: bool, brake_pressed: bool,
             accel: float, stopping: bool) -> LongAccelDotMode:
    if not ready or not long_active or gas_pressed or brake_pressed:
      return self.reset()

    if stopping or accel <= BRAKE_ENTER_ACCEL:
      self.brake_latched = True
    elif self.brake_latched and accel >= BRAKE_EXIT_ACCEL and not stopping:
      self.brake_latched = False

    if self.brake_latched:
      self.mode = LongAccelDotMode.BRAKE
    elif accel > GAS_ACCEL:
      self.mode = LongAccelDotMode.GAS
    elif accel < DRAG_ACCEL:
      self.mode = LongAccelDotMode.DRAG
    else:
      self.mode = LongAccelDotMode.NEUTRAL

    return self.mode
