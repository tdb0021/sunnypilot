"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import raylib_nb as rl
from opendbc.car.structs import car

from openpilot.selfdrive.ui.onroad.hud_renderer import COLORS
from openpilot.selfdrive.ui.sunnypilot.onroad.long_accel_dot_state import LongAccelDotMode, LongAccelDotState
from openpilot.selfdrive.ui.ui_state import ui_state

LongCtrlState = car.CarControl.Actuators.LongControlState

# Logical comma 3X coords (2160x1080). Speed readout is vertically centered at y=180.
DOT_RADIUS = 18.0
BACKING_RADIUS = 26.0
GLOW_RADIUS = 30.0
OUTLINE_THICKNESS = 2.0
SPEED_CENTER_Y = 180.0
# Fixed offset from screen center so the dot stays put across 1/2/3-digit speeds.
# Widest 3-digit Inter Bold readout is ~353 px ("200"); leave a gap past that half-width.
DOT_OFFSET_X = 230.0

MODE_COLORS = {
  LongAccelDotMode.GAS: rl.Color(72, 232, 128, 255),
  LongAccelDotMode.DRAG: rl.Color(255, 184, 54, 255),
  LongAccelDotMode.BRAKE: rl.Color(255, 59, 48, 255),
}
NEUTRAL_DOT_COLOR = rl.Color(90, 94, 98, 150)


class LongAccelDotRenderer:
  def __init__(self):
    self.state = LongAccelDotState()
    self.mode: LongAccelDotMode = LongAccelDotMode.NEUTRAL

  def update(self) -> None:
    ready = (
      ui_state.received_since_started("carControl")
      and ui_state.received_since_started("carOutput")
      and ui_state.received_since_started("carState")
    )
    if not ready:
      self.mode = self.state.update(
        ready=False, long_active=False, gas_pressed=False, brake_pressed=False, accel=0.0, stopping=False,
      )
      return

    sm = ui_state.sm
    car_control = sm["carControl"]
    car_state = sm["carState"]
    accel = float(sm["carOutput"].actuatorsOutput.accel)
    stopping = car_control.actuators.longControlState == LongCtrlState.stopping

    self.mode = self.state.update(
      ready=True,
      long_active=bool(car_control.longActive),
      gas_pressed=bool(car_state.gasPressed),
      brake_pressed=bool(car_state.brakePressed),
      accel=accel,
      stopping=stopping,
    )

  def render(self, rect: rl.Rectangle) -> None:
    center = rl.Vector2(rect.x + rect.width / 2 + DOT_OFFSET_X, SPEED_CENTER_Y)

    rl.draw_circle_v(center, BACKING_RADIUS, COLORS.BLACK_TRANSLUCENT)
    rl.draw_ring(
      center,
      BACKING_RADIUS - OUTLINE_THICKNESS,
      BACKING_RADIUS,
      0,
      360,
      36,
      COLORS.BORDER_TRANSLUCENT,
    )

    if self.mode == LongAccelDotMode.NEUTRAL:
      rl.draw_circle_v(center, DOT_RADIUS, NEUTRAL_DOT_COLOR)
      return

    color = MODE_COLORS[self.mode]
    glow = rl.Color(color.r, color.g, color.b, 70)
    rl.draw_circle_v(center, GLOW_RADIUS, glow)
    rl.draw_circle_v(center, DOT_RADIUS, color)
