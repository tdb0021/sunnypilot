"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import raylib_nb as rl

from openpilot.selfdrive.ui.onroad.hud_renderer import COLORS
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.no_lead_buffer import is_ram_hd_long
from openpilot.sunnypilot.selfdrive.controls.lib.ram_hd_gps_long import RamHdGpsLong
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached


class GpsLongStatusRenderer:
  """Brief on-road label while a Ram HD GPS slowdown or coast is active."""

  def __init__(self):
    self._ctl = None
    self._label = ""
    self._font = gui_app.font(FontWeight.BOLD)
    self._last_t = time.monotonic()

  def _ensure(self) -> bool:
    if ui_state.CP is None or not is_ram_hd_long(ui_state.CP):
      self._label = ""
      return False
    if self._ctl is None:
      try:
        self._ctl = RamHdGpsLong()
      except Exception:
        return False
    return True

  def update(self) -> None:
    if not self._ensure():
      return
    now = time.monotonic()
    dt = max(now - self._last_t, 1e-3)
    self._last_t = now
    try:
      sm = ui_state.sm
      v_ego = float(sm['carState'].vEgo)
      gas = bool(sm['carState'].gasPressed)
      cmd = self._ctl.update_from_sm(sm, v_ego, gas, dt, now)
      long_active = bool(sm['carControl'].longActive)
      self._label = cmd.label if long_active and cmd.active and cmd.label else ""
    except Exception:
      self._label = ""

  def render(self, rect: rl.Rectangle) -> None:
    if not self._label:
      return
    size = 36
    pad_x, pad_y = 16, 8
    text_sz = measure_text_cached(self._font, self._label, size)
    box_w = text_sz.x + pad_x * 2
    box_h = text_sz.y + pad_y * 2
    x = rect.x + (rect.width - box_w) / 2
    y = rect.y + 250
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, box_w, box_h), 0.3, 8, COLORS.BLACK_TRANSLUCENT)
    rl.draw_text_ex(self._font, self._label, rl.Vector2(x + pad_x, y + pad_y), size, 0, rl.Color(255, 210, 70, 255))
