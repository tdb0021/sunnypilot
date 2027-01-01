import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.sunnypilot.selfdrive.controls.lib.no_lead_buffer import NO_LEAD_PI_FLOOR, no_lead_buffer_integrator, \
  NO_LEAD_OVS_PI_MIN, NO_LEAD_OVS_BRAKE_HOLD, NO_LEAD_SLEW
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.grade_ff import GradeFF, ram_hd_grade_ff_enabled
from opendbc.car.chrysler.values import CarControllerParams
from openpilot.selfdrive.modeld.constants import ModelConstants

# Ram HD lead approach: PI must not enter friction braking while the planner is still above brake entry.
RAM_HD_LEAD_PI_FLOOR = -0.65
RAM_HD_BRAKE_I_MIN = -0.10


def _ram_hd_long(CP) -> bool:
  return bool(getattr(CP, "openpilotLongitudinalControl", False) and getattr(CP, "brand", None) == "chrysler"
              and getattr(CP, "carFingerprint", None) == "RAM_HD_5TH_GEN")

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(CP_SP, active, long_control_state,
                             should_stop, brake_pressed, cruise_standstill):
  # Gas Interceptor
  cruise_standstill = cruise_standstill and not CP_SP.enableGasInterceptor

  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LongControl:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    # Ram HD no-lead overspeed: True while the gentle friction-brake hold is being requested (see no_lead_buffer.py).
    self.ovs_brake = False
    self.no_lead_prev = False
    # Ram HD uphill grade FF. Off for every other car (and for SimpleNamespace test CPs).
    self.grade_ff_enabled = ram_hd_grade_ff_enabled(CP)
    self.grade_ff = GradeFF(dt=DT_CTRL)
    self.last_grade_ff = 0.0
    self._grade_ff_log_t = 0.0
    # True while the last Ram HD command was in friction-brake mode (entered at -0.70, left at -0.30).
    self.esp_brake = False
    # True while the Ram HD lead PI floor is holding the command above brake entry.
    self.lead_floor_active = False

  def reset(self):
    self.pid.reset()
    self.ovs_brake = False
    self.no_lead_prev = False
    self.esp_brake = False
    self.lead_floor_active = False
    # Pitch filter is cleared on disengage; the applied FF itself ramps to 0 in GradeFF.update.

  def _grade_ff(self, active, CS, pitch, pose_valid, pid_state, v_cruise, lead_gate, radar_ok):
    if not self.grade_ff_enabled:
      self.last_grade_ff = 0.0
      return 0.0
    standstill = bool(getattr(CS, "standstill", False) or CS.cruiseState.standstill)
    gas_pressed = bool(getattr(CS, "gasPressed", False))
    steer = getattr(CS, "steeringAngleDeg", None)
    self.last_grade_ff = self.grade_ff.update(
      pitch, active=bool(active and pid_state), gas_pressed=gas_pressed, v_ego=float(CS.vEgo),
      standstill=standstill, pose_valid=bool(pose_valid), disengage=not active,
      a_ego=float(CS.aEgo), brake_pressed=bool(CS.brakePressed),
      steering_angle_deg=None if steer is None else float(steer),
      v_cruise=v_cruise, lead_gate=bool(lead_gate), radar_ok=bool(radar_ok))
    self._grade_ff_log_t += DT_CTRL
    if self._grade_ff_log_t >= 1.0:
      self._grade_ff_log_t = 0.0
      # controlsState.ufAccelCmd is pid.f, which includes this grade FF on Ram HD.
      cloudlog.info("grade_ff a=%.3f offset_deg=%.3f gate=%s learned_s=%.1f ufAccelCmd_includes_grade_ff",
                    self.last_grade_ff, self.grade_ff.offset_deg, self.grade_ff.last_gate,
                    self.grade_ff.learned_time)
    return self.last_grade_ff

  def update(self, active, CS, a_target, should_stop, accel_limits, in_buffer=False, gas_windup_ok=False,
             ovs_ref=None, ovs_release=False, pitch=None, pose_valid=False, v_cruise=None,
             lead_gate=False, radar_ok=True, fcw=False):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    was_stopping = self.long_control_state == LongCtrlState.stopping
    self.long_control_state = long_control_state_trans(self.CP_SP, active, self.long_control_state,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill)
    pid_state = self.long_control_state == LongCtrlState.pid
    a_grade = self._grade_ff(active, CS, pitch, pose_valid, pid_state, v_cruise, lead_gate, radar_ok)

    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      # First stopping frame starts from the harder of the last command and the plan, not a coasting last command.
      output_accel = min(self.last_output_accel, a_target) if not was_stopping else self.last_output_accel
      if output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        # TODO: can we just go straight to stopAccel?
        output_accel -= 1.0 * DT_CTRL  # m/s^2/s while trying to stop
      self.reset()

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      no_lead = in_buffer or ovs_ref is not None
      if ovs_ref is not None:
        # Ram HD no-lead overspeed: track a mild measured decel, not the set speed; no wind-up past brake entry.
        # Grade FF is part of the PID feedforward so anti-windup sees plan + grade before clipping.
        # Keep the accel error on the overspeed ref; grade is not a new tracking target.
        ovs_ff = max(a_target, ovs_ref)
        ff = ovs_ff + a_grade
        output_accel = self.pid.update(ovs_ff - CS.aEgo, speed=CS.vEgo, feedforward=ff)
        i_min = min(0.0, NO_LEAD_OVS_PI_MIN - ovs_ff)
        if self.pid.i < i_min:
          self.pid.i = i_min
          output_accel = float(np.clip(self.pid.p + self.pid.i + self.pid.d + self.pid.f, accel_limits[0], accel_limits[1]))
      elif in_buffer:
        # Ram HD no-lead buffer (no_lead_buffer.in_no_lead_buffer): no gas wind-up over the set speed (under it,
        # gas_windup_ok), and decel is kept at or above closed throttle (NO_LEAD_PI_FLOOR), never the friction brake.
        i_prev = self.pid.i
        output_accel = self.pid.update(error, speed=CS.vEgo, feedforward=a_target + a_grade)
        i_new = no_lead_buffer_integrator(i_prev, self.pid.i, a_target, gas_windup_ok)
        if i_new != self.pid.i:
          self.pid.i = i_new
          output_accel = float(np.clip(self.pid.p + self.pid.i + self.pid.d + self.pid.f, accel_limits[0], accel_limits[1]))
        if a_target > NO_LEAD_PI_FLOOR:
          output_accel = max(output_accel, NO_LEAD_PI_FLOOR)  # belt and braces: no friction brake from the PI in the buffer
      else:
        output_accel = self.pid.update(error, speed=CS.vEgo,
                                       feedforward=a_target + a_grade)
        if _ram_hd_long(self.CP) and not fcw and not should_stop:
          output_accel = self._ram_hd_lead_brake_limits(output_accel, a_target, accel_limits)

      released = False
      if self.ovs_brake:
        if ovs_release or not no_lead:
          self.ovs_brake = False
          if no_lead:
            # Back at the set speed: hand back at the brake exit value with nothing stored in the integrator.
            self.pid.i = CarControllerParams.BRAKE_EXIT_ACCEL - self.pid.f
            output_accel = CarControllerParams.BRAKE_EXIT_ACCEL
            released = True
      elif ovs_ref is not None and self.last_output_accel <= CarControllerParams.BRAKE_ENTER_ACCEL:
        # The last request put the carcontroller in brake mode: ACC_DECEL is now a measured-decel target.
        self.ovs_brake = True
      if self.ovs_brake:
        output_accel = min(ovs_ref if ovs_ref is not None else NO_LEAD_OVS_BRAKE_HOLD, NO_LEAD_OVS_BRAKE_HOLD)
      elif no_lead and self.no_lead_prev and not released:
        step = NO_LEAD_SLEW * DT_CTRL
        slewed = float(np.clip(output_accel, self.last_output_accel - step, self.last_output_accel + step))
        if slewed != output_accel:
          self.pid.i += slewed - output_accel  # keep the integrator equal to what was sent
          output_accel = slewed
      self.no_lead_prev = no_lead
      if _ram_hd_long(self.CP):
        if output_accel <= CarControllerParams.BRAKE_ENTER_ACCEL:
          self.esp_brake = True
        elif output_accel >= CarControllerParams.BRAKE_EXIT_ACCEL:
          self.esp_brake = False

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel

  def _ram_hd_lead_brake_limits(self, output_accel, a_target, accel_limits):
    """Keep a mild planner request from entering the friction brake on PI windup alone."""
    hard_plan = a_target <= CarControllerParams.BRAKE_ENTER_ACCEL
    if self.lead_floor_active and (hard_plan or self.esp_brake):
      # The floor raised the integrator. Drop that stored value so a harder plan is not held soft.
      self.pid.i = 0.0
      self.lead_floor_active = False
      output_accel = float(np.clip(self.pid.p + self.pid.i + self.pid.d + self.pid.f, accel_limits[0], accel_limits[1]))
    if self.esp_brake:
      # Mild brake entries keep the -0.10 windup cap. A plan at or below -1.0 may wind down to the plan.
      if a_target > -1.0 and self.pid.i < RAM_HD_BRAKE_I_MIN:
        self.pid.i = RAM_HD_BRAKE_I_MIN
        output_accel = float(np.clip(self.pid.p + self.pid.i + self.pid.d + self.pid.f, accel_limits[0], accel_limits[1]))
      elif a_target <= -1.0:
        # Do not let the integrator hold the command softer than the plan.
        if output_accel > a_target:
          self.pid.i += a_target - output_accel
          output_accel = float(np.clip(self.pid.p + self.pid.i + self.pid.d + self.pid.f, accel_limits[0], accel_limits[1]))
      return output_accel
    if hard_plan:
      if output_accel > a_target:
        self.pid.i += a_target - output_accel
        output_accel = float(np.clip(self.pid.p + self.pid.i + self.pid.d + self.pid.f, accel_limits[0], accel_limits[1]))
      return output_accel
    i_min = RAM_HD_LEAD_PI_FLOOR - self.pid.p - self.pid.d - self.pid.f
    if self.pid.i < i_min:
      self.pid.i = i_min
    output_accel = float(np.clip(self.pid.p + self.pid.i + self.pid.d + self.pid.f, accel_limits[0], accel_limits[1]))
    self.lead_floor_active = True
    return max(output_accel, RAM_HD_LEAD_PI_FLOOR)
