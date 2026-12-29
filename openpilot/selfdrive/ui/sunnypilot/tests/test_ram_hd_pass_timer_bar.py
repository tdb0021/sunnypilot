"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest

from openpilot.selfdrive.ui.sunnypilot.onroad.pass_timer_bar import pass_timer_fill_width
from openpilot.sunnypilot.selfdrive.controls.lib.ram_hd_auto_lane_change import PROMPT_TIMEOUT_S


class TestRamHdPassTimerBar(unittest.TestCase):
  def test_timeout_is_15_seconds(self):
    self.assertEqual(PROMPT_TIMEOUT_S, 15.0)

  def test_fill_width_drains_from_full_to_empty(self):
    self.assertEqual(pass_timer_fill_width(1.0, 400.0), 400.0)
    self.assertEqual(pass_timer_fill_width(0.5, 400.0), 200.0)
    self.assertEqual(pass_timer_fill_width(0.0, 400.0), 0.0)

  def test_fill_width_clamps(self):
    self.assertEqual(pass_timer_fill_width(1.5, 400.0), 400.0)
    self.assertEqual(pass_timer_fill_width(-0.2, 400.0), 0.0)
