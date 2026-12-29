"""Onroad Ram HD parking-lot torque test controls.

+1 / -1 change the live steering command ceiling. HOLD L / HOLD R ramp the
command to that ceiling while openpilot steering is engaged and speed is under
20 mph. The card owns the live limit and writes it back for display.
"""
from __future__ import annotations

import raylib_nb as rl

from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from opendbc.car.chrysler.ram_hd_torque_test import BASE_LIMIT, CEILING, RamHdTorqueTestUi
from opendbc.car.chrysler.values import CAR

BUTTON_W = 150
BUTTON_H = 78
GAP = 12
PANEL_PAD = 16


def is_ram_hd() -> bool:
  return ui_state.CP is not None and ui_state.CP.carFingerprint == CAR.RAM_HD_5TH_GEN


def button_rects(panel: rl.Rectangle) -> dict[str, rl.Rectangle]:
  x = panel.x + PANEL_PAD
  y = panel.y + 118
  return {
    "up": rl.Rectangle(x, y, BUTTON_W, BUTTON_H),
    "down": rl.Rectangle(x + BUTTON_W + GAP, y, BUTTON_W, BUTTON_H),
    "left": rl.Rectangle(x, y + BUTTON_H + GAP, BUTTON_W, BUTTON_H),
    "right": rl.Rectangle(x + BUTTON_W + GAP, y + BUTTON_H + GAP, BUTTON_W, BUTTON_H),
  }


def panel_rect(content: rl.Rectangle) -> rl.Rectangle:
  width = PANEL_PAD * 2 + BUTTON_W * 2 + GAP
  height = 300
  return rl.Rectangle(content.x + content.width - width - 24, content.y + 250, width, height)


def hit_button(rects: dict[str, rl.Rectangle], x: float, y: float) -> str | None:
  point = rl.Vector2(x, y)
  for name, rect in rects.items():
    if rl.check_collision_point_rec(point, rect):
      return name
  return None


class RamHdTorqueTestOverlay:
  def __init__(self):
    self._ui = RamHdTorqueTestUi()
    self._font = gui_app.font(FontWeight.BOLD)
    self._started = False
    self._rects: dict[str, rl.Rectangle] = {}
    self._panel = rl.Rectangle()
    self._held: str | None = None
    self._status = self._ui.read_status()

  def _sync_car_start(self) -> None:
    started = bool(ui_state.started)
    if started and not self._started:
      self._ui.reset()
      self._held = None
    if not started:
      self._ui.set_hold(0)
      self._held = None
    self._started = started

  def update(self) -> None:
    self._sync_car_start()
    if not is_ram_hd():
      return
    self._status = self._ui.read_status()

  def render(self, rect: rl.Rectangle) -> None:
    if not is_ram_hd() or not ui_state.started:
      self._rects = {}
      return

    self._panel = panel_rect(rect)
    self._rects = button_rects(self._panel)
    rl.draw_rectangle_rounded(self._panel, 0.08, 8, rl.Color(0, 0, 0, 180))

    limit = int(self._status.get("limit", BASE_LIMIT))
    applied = int(self._status.get("applied", 0))
    fault = self._status.get("fault_limit")
    speed_ok = bool(self._status.get("speed_ok", True))
    lat_active = bool(self._status.get("lat_active", False))

    title = f"STEER MAX {limit}"
    rl.draw_text_ex(self._font, title, rl.Vector2(self._panel.x + PANEL_PAD, self._panel.y + 12), 36, 0, rl.Color(255, 210, 70, 255))
    sub = f"applied {applied}   ceiling {CEILING}"
    rl.draw_text_ex(self._font, sub, rl.Vector2(self._panel.x + PANEL_PAD, self._panel.y + 52), 24, 0, rl.WHITE)
    hint = "under 20 mph, steering engaged" if speed_ok else "slow below 20 mph"
    if fault is not None:
      hint = f"FAULT AT {int(fault)}"
    elif not lat_active:
      hint = "engage steering to hold"
    rl.draw_text_ex(self._font, hint, rl.Vector2(self._panel.x + PANEL_PAD, self._panel.y + 82), 22, 0,
                    rl.Color(255, 90, 90, 255) if fault is not None else rl.Color(200, 200, 200, 255))

    labels = {"up": "+1", "down": "-1", "left": "HOLD L", "right": "HOLD R"}
    enabled = {
      "up": fault is None and speed_ok and limit < CEILING,
      "down": fault is None and speed_ok and limit > BASE_LIMIT,
      "left": fault is None and speed_ok and lat_active,
      "right": fault is None and speed_ok and lat_active,
    }
    for name, button in self._rects.items():
      pressed = self._held == name
      bg = rl.Color(70, 91, 234, 230) if pressed else rl.Color(51, 51, 51, 230)
      if not enabled[name]:
        bg = rl.Color(40, 40, 40, 180)
      rl.draw_rectangle_rounded(button, 0.2, 8, bg)
      text = labels[name]
      size = 32
      tw = measure_text_cached(self._font, text, size)
      rl.draw_text_ex(self._font, text, rl.Vector2(button.x + (button.width - tw.x) / 2, button.y + 22), size, 0, rl.WHITE)

  def handle_press(self, x: float, y: float) -> bool:
    if not self._rects:
      return False
    name = hit_button(self._rects, x, y)
    if name is None:
      return False
    self._held = name
    status = self._ui.read_status()
    speed_ok = bool(status.get("speed_ok", True))
    fault = status.get("fault_limit")
    if name == "up" and fault is None and speed_ok:
      self._ui.press_up()
    elif name == "down" and fault is None and speed_ok:
      self._ui.press_down()
    elif name == "left" and fault is None and speed_ok:
      self._ui.set_hold(1)
    elif name == "right" and fault is None and speed_ok:
      self._ui.set_hold(-1)
    return True

  def handle_release(self) -> None:
    if self._held in ("left", "right"):
      self._ui.set_hold(0)
    self._held = None

  def handle_move(self, x: float, y: float, down: bool) -> None:
    if not down:
      return
    if self._held in ("left", "right"):
      name = hit_button(self._rects, x, y) if self._rects else None
      if name != self._held:
        self._ui.set_hold(0)
        self._held = None
