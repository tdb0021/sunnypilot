"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest

from openpilot.selfdrive.ui.sunnypilot.onroad.long_accel_dot_state import (
  BRAKE_ENTER_ACCEL,
  BRAKE_EXIT_ACCEL,
  DRAG_ACCEL,
  GAS_ACCEL,
  LongAccelDotMode,
  LongAccelDotState,
)


def step(state: LongAccelDotState, **kwargs) -> LongAccelDotMode:
  defaults = dict(
    ready=True,
    long_active=True,
    gas_pressed=False,
    brake_pressed=False,
    accel=0.0,
    stopping=False,
  )
  defaults.update(kwargs)
  return state.update(**defaults)


class TestLongAccelDotState(unittest.TestCase):
  def setUp(self):
    self.state = LongAccelDotState()

  def test_thresholds_match_ram_hd_brake_hysteresis(self):
    self.assertEqual(BRAKE_ENTER_ACCEL, -0.7)
    self.assertEqual(BRAKE_EXIT_ACCEL, -0.3)
    self.assertEqual(GAS_ACCEL, 0.05)
    self.assertEqual(DRAG_ACCEL, -0.05)

  def test_packets_not_ready_shows_neutral_and_resets_latch(self):
    self.assertEqual(step(self.state, accel=-1.0), LongAccelDotMode.BRAKE)
    self.assertTrue(self.state.brake_latched)
    self.assertEqual(step(self.state, ready=False, accel=-1.0), LongAccelDotMode.NEUTRAL)
    self.assertFalse(self.state.brake_latched)
    # After packets return, a mild decel must not resume brake without a new enter.
    self.assertEqual(step(self.state, accel=-0.5), LongAccelDotMode.DRAG)

  def test_disengaged_resets_latch(self):
    self.assertEqual(step(self.state, accel=-0.8), LongAccelDotMode.BRAKE)
    self.assertEqual(step(self.state, long_active=False, accel=-0.8), LongAccelDotMode.NEUTRAL)
    self.assertFalse(self.state.brake_latched)
    self.assertEqual(step(self.state, accel=-0.5), LongAccelDotMode.DRAG)

  def test_gas_override_resets_latch(self):
    self.assertEqual(step(self.state, accel=-0.9), LongAccelDotMode.BRAKE)
    self.assertEqual(step(self.state, gas_pressed=True, accel=-0.9), LongAccelDotMode.NEUTRAL)
    self.assertFalse(self.state.brake_latched)
    self.assertEqual(step(self.state, accel=-0.4), LongAccelDotMode.DRAG)

  def test_brake_override_resets_latch(self):
    self.assertEqual(step(self.state, accel=-0.9), LongAccelDotMode.BRAKE)
    self.assertEqual(step(self.state, brake_pressed=True, accel=-0.9), LongAccelDotMode.NEUTRAL)
    self.assertFalse(self.state.brake_latched)
    self.assertEqual(step(self.state, accel=0.2), LongAccelDotMode.GAS)

  def test_gas_neutral_and_drag_thresholds(self):
    self.assertEqual(step(self.state, accel=0.05), LongAccelDotMode.NEUTRAL)
    self.assertEqual(step(self.state, accel=-0.05), LongAccelDotMode.NEUTRAL)
    self.assertEqual(step(self.state, accel=0.0), LongAccelDotMode.NEUTRAL)
    self.assertEqual(step(self.state, accel=0.051), LongAccelDotMode.GAS)
    self.assertEqual(step(self.state, accel=-0.051), LongAccelDotMode.DRAG)
    self.assertEqual(step(self.state, accel=-0.69), LongAccelDotMode.DRAG)

  def test_brake_enters_at_minus_0_7(self):
    self.assertEqual(step(self.state, accel=-0.699), LongAccelDotMode.DRAG)
    self.assertFalse(self.state.brake_latched)
    self.assertEqual(step(self.state, accel=-0.7), LongAccelDotMode.BRAKE)
    self.assertTrue(self.state.brake_latched)

  def test_brake_hysteresis_holds_until_minus_0_3(self):
    self.assertEqual(step(self.state, accel=-0.7), LongAccelDotMode.BRAKE)
    self.assertEqual(step(self.state, accel=-0.5), LongAccelDotMode.BRAKE)
    self.assertEqual(step(self.state, accel=-0.31), LongAccelDotMode.BRAKE)
    self.assertEqual(step(self.state, accel=-0.3), LongAccelDotMode.DRAG)
    self.assertFalse(self.state.brake_latched)
    # Unlatched, -0.5 stays in the coast/drag band.
    self.assertEqual(step(self.state, accel=-0.5), LongAccelDotMode.DRAG)

  def test_stopping_forces_and_holds_brake(self):
    self.assertEqual(step(self.state, accel=0.0, stopping=True), LongAccelDotMode.BRAKE)
    self.assertTrue(self.state.brake_latched)
    # Stay latched while stopping even after accel recovers past the exit threshold.
    self.assertEqual(step(self.state, accel=-0.1, stopping=True), LongAccelDotMode.BRAKE)
    # Leaving stopping above the exit threshold releases to the accel band.
    self.assertEqual(step(self.state, accel=-0.1, stopping=False), LongAccelDotMode.DRAG)
    self.assertFalse(self.state.brake_latched)

  def test_stopping_release_below_exit_keeps_brake_until_minus_0_3(self):
    self.assertEqual(step(self.state, accel=-0.2, stopping=True), LongAccelDotMode.BRAKE)
    self.assertEqual(step(self.state, accel=-0.4, stopping=False), LongAccelDotMode.BRAKE)
    self.assertTrue(self.state.brake_latched)
    self.assertEqual(step(self.state, accel=-0.3, stopping=False), LongAccelDotMode.DRAG)

  def test_override_during_stopping_clears_brake(self):
    self.assertEqual(step(self.state, accel=-0.2, stopping=True), LongAccelDotMode.BRAKE)
    self.assertEqual(step(self.state, gas_pressed=True, accel=-0.2, stopping=True), LongAccelDotMode.NEUTRAL)
    self.assertFalse(self.state.brake_latched)
