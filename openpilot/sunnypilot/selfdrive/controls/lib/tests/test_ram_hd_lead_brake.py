#!/usr/bin/env python3
import unittest
from types import SimpleNamespace

from openpilot.cereal import custom
from openpilot.selfdrive.controls.lib.longcontrol import (
  RAM_HD_BRAKE_I_MIN, RAM_HD_LEAD_PI_FLOOR, LongControl, LongCtrlState,
)
from opendbc.car.chrysler.values import CarControllerParams

LIMITS = (-3.5, 2.0)


def _cp():
  return SimpleNamespace(brand="chrysler", carFingerprint="RAM_HD_5TH_GEN", openpilotLongitudinalControl=True,
                         longitudinalTuning=SimpleNamespace(kiBP=[0.], kiV=[0.3]), stopAccel=-2.0)


def _cs(a_ego, v_ego=25.0):
  return SimpleNamespace(aEgo=a_ego, vEgo=v_ego, brakePressed=False, gasPressed=False,
                         standstill=False, steeringAngleDeg=0.0,
                         cruiseState=SimpleNamespace(standstill=False), vCruise=108.0)


class TestRamHdLeadPiFloor(unittest.TestCase):
  def _loc(self):
    loc = LongControl(_cp(), custom.CarParamsSP.new_message())
    loc.update(True, _cs(0.0), 0.0, False, LIMITS)
    loc.pid.i = 0.0
    return loc

  def test_mild_plan_with_coast_shortfall_never_enters_brake(self):
    loc = self._loc()
    # Planner asks -0.5. Closed throttle only gives about -0.30, so the PI wants more decel.
    outs = []
    for _ in range(400):
      outs.append(loc.update(True, _cs(-0.30), -0.5, False, LIMITS))
    self.assertTrue(all(a >= RAM_HD_LEAD_PI_FLOOR - 1e-6 for a in outs))
    self.assertTrue(all(a > CarControllerParams.BRAKE_ENTER_ACCEL for a in outs))
    self.assertFalse(loc.esp_brake)

  def test_planner_request_past_brake_entry_passes_through(self):
    loc = self._loc()
    out = None
    for _ in range(20):
      out = loc.update(True, _cs(-0.30), -0.9, False, LIMITS)
    self.assertLessEqual(out, -0.9 + 1e-6)
    self.assertTrue(loc.esp_brake)
    self.assertGreaterEqual(loc.pid.i, RAM_HD_BRAKE_I_MIN - 1e-6)

  def test_stopping_is_unchanged(self):
    loc = self._loc()
    loc.update(True, _cs(-0.2), -0.5, False, LIMITS)
    out = loc.update(True, _cs(-0.2), -0.5, True, LIMITS)
    self.assertEqual(loc.long_control_state, LongCtrlState.stopping)
    self.assertLess(out, 0.0)


if __name__ == "__main__":
  unittest.main()
