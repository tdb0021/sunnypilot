from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import custom
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState, long_control_state_trans


class TestLongControlStateTransition(OpenpilotTestCase):

  def test_stay_stopped(self):
    CP_SP = custom.CarParamsSP.new_message()
    active = True
    current_state = LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid
    active = False
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.off

  def test_engage(self):
    CP_SP = custom.CarParamsSP.new_message()
    active = True
    current_state = LongCtrlState.off
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = long_control_state_trans(CP_SP, active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid




class TestLongControlNoLeadBuffer(OpenpilotTestCase):
  """Ram HD no-lead buffer: in_buffer stops gas wind-up and stops decel wind-up at NO_LEAD_PI_FLOOR."""
  LIMITS = (-3.5, 2.0)

  def _loc(self, i0):
    from types import SimpleNamespace
    from openpilot.selfdrive.controls.lib.longcontrol import LongControl
    CP = SimpleNamespace(longitudinalTuning=SimpleNamespace(kiBP=[0.], kiV=[0.3]), stopAccel=-2.0)
    loc = LongControl(CP, custom.CarParamsSP.new_message())
    loc.update(True, self._cs(0.0), 0.0, False, self.LIMITS)
    loc.pid.i = i0
    return loc

  def _cs(self, a_ego, v_ego=24.8):
    from types import SimpleNamespace
    return SimpleNamespace(aEgo=a_ego, vEgo=v_ego, brakePressed=False, cruiseState=SimpleNamespace(standstill=False))

  def _run(self, loc, a_ego, a_target, n, in_buffer):
    return [loc.update(True, self._cs(a_ego), a_target, False, self.LIMITS, in_buffer) for _ in range(n)]

  def test_downgrade_creep_winds_to_closed_throttle_not_the_brake(self):
    from opendbc.car.chrysler.values import CarControllerParams
    from openpilot.sunnypilot.selfdrive.controls.lib.no_lead_buffer import NO_LEAD_PI_FLOOR
    # Normal PI (route 0000001d 12:02): plan -0.15, truck creeping +0.05 winds past the -0.7 brake entry.
    out = self._run(self._loc(-0.14), 0.05, -0.15, 2000, False)
    self.assertLess(out[-1], CarControllerParams.BRAKE_ENTER_ACCEL)
    # In the buffer: winds down to the floor and stops there.
    loc = self._loc(-0.14)
    out = self._run(loc, 0.05, -0.15, 6000, True)
    self.assertAlmostEqual(min(out), NO_LEAD_PI_FLOOR, places=6)
    self.assertAlmostEqual(out[-1], NO_LEAD_PI_FLOOR, places=6)
    self.assertGreater(min(out), CarControllerParams.BRAKE_ENTER_ACCEL)
    # An integrator already past the floor holds (no further wind-up).
    loc = self._loc(-0.6)
    self._run(loc, 0.05, -0.15, 1000, True)
    self.assertAlmostEqual(loc.pid.i, -0.6, places=9)

  def test_slowing_truck_does_not_wind_up_gas(self):
    loc = self._loc(0.3)
    self._run(loc, -0.3, -0.1, 3000, True)
    self.assertAlmostEqual(loc.pid.i, 0.3, places=9)
    out = self._run(self._loc(0.3), -0.3, -0.1, 3000, False)
    self.assertGreater(out[-1], 1.0)
    # A decel integrator unwinds while the truck slows more than the plan, and stops at zero.
    loc = self._loc(-0.4)
    out = self._run(loc, -0.4, -0.1, 6000, True)
    self.assertEqual(loc.pid.i, 0.0)
    self.assertAlmostEqual(out[-1], -0.1, places=6)

  def test_gas_integrator_unwinds(self):
    # gas from the climb to the set speed unwinds while the truck accelerates past the plan
    loc = self._loc(0.5)
    out = self._run(loc, 0.3, -0.1, 300, True)
    self.assertLess(out[-1], out[0])
    self.assertLess(loc.pid.i, 0.5)

  def test_plan_request_passes_through_and_normal_pi_resumes(self):
    loc = self._loc(-0.14)
    self.assertAlmostEqual(loc.update(True, self._cs(0.05), -1.2, False, self.LIMITS, True), -1.34, places=6)
    loc.update(True, self._cs(0.0), 0.0, False, self.LIMITS)
    self.assertAlmostEqual(loc.pid.i, -0.14, places=9)
    loc.update(True, self._cs(0.1), 0.0, False, self.LIMITS)
    self.assertLess(loc.pid.i, -0.14)

