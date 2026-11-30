import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.values import RAM_DT, RAM_HD, RAM_CARS, CUSW_CARS, CarControllerParams, ChryslerFlags
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.sunnypilot.car.chrysler.carcontroller_ext import CarControllerExt
from opendbc.sunnypilot.car.chrysler.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.chrysler.mads import MadsCarController
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP

LongCtrlState = structs.CarControl.Actuators.LongControlState

DAS_3_DT = 2 * DT_CTRL  # DAS_3 is sent every other control frame (50 Hz)


def torque_base(v_ego):
  """Zero-accel hold torque (Nm) at this speed."""
  p = CarControllerParams
  return float(np.interp(v_ego, p.TORQUE_MAP_BP, p.TORQUE_BASE))


def torque_gain(v_ego):
  """Torque per m/s^2 of requested accel (Nm) at this speed."""
  p = CarControllerParams
  return float(np.interp(v_ego, p.TORQUE_MAP_BP, p.TORQUE_GAIN))


class CarController(CarControllerBase, MadsCarController, CarControllerExt, IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    MadsCarController.__init__(self)
    CarControllerExt.__init__(self, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.apply_torque_last = 0

    self.hud_count = 0
    self.last_lkas_falling_edge = 0
    self.lkas_control_bit_prev = False
    self.last_button_frame = 0

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self.accel = 0.0
    # Last DAS_3 torque we sent while openpilot long is driving it. None when there is nothing to ramp from.
    self.torque_last = None
    # True while the friction brake request is on. Entered at BRAKE_ENTER_ACCEL (-0.7), left at BRAKE_EXIT_ACCEL (-0.3).
    self.brake_mode = False
    # True while holding a stop: the friction brake stays on at STOP_HOLD_DECEL until driving off.
    self.stop_hold = False
    # Ram HD drag-state torque window (see DRAG_* in values.py). True while the coast request is pinned
    # at COAST_TORQUE_FLOOR; drag_frame is the controller frame it was entered on (for the minimum dwell).
    self.drag = False
    self.drag_frame = 0

  def update(self, CC, CC_SP, CS, now_nanos):
    MadsCarController.update(self, CC, CC_SP, CS)
    can_sends = []

    lkas_active = CC.latActive and self.lkas_control_bit_prev

    # cruise buttons
    if self.CP.openpilotLongitudinalControl and self.CP.carFingerprint in RAM_HD:
      # The panda does not forward the wheel buttons to the stock ACC module (DASM, bus 2) in this mode.
      # Re-send every real frame with SET cleared, so Set+/Set-/Resume cannot engage stock ACC. Cancel,
      # on/off and distance pass. Stock ACC that is still active (for example left over from before
      # openpilot started) is canceled in the same frame, with the real counter.
      cancel = CC.cruiseControl.cancel or CS.stock_acc_active
      for real in CS.cruise_button_frames:
        can_sends.append(chryslercan.create_cruise_buttons_mirror(self.packer, CS.cruise_btns, 2, real, cancel))
    elif (self.frame - self.last_button_frame) * DT_CTRL > 0.05:
      das_bus = 2 if self.CP.carFingerprint in RAM_CARS else 0

      # ACC cancellation. Stock ACC on the DASM bus engages from forwarded buttons;
      # while it is active, cancel it on that same bus. The limiter is the existing
      # one: more than 50 ms since the last button, so this cannot outrun it.
      stock_cancel = self.CP.openpilotLongitudinalControl and CS.stock_acc_active
      if CC.cruiseControl.cancel or stock_cancel:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.cruise_btns, CS.button_counter + 1, das_bus, cancel=True))

      # ACC resume from standstill
      elif CC.cruiseControl.resume:
        self.last_button_frame = self.frame
        can_sends.append(chryslercan.create_cruise_buttons(self.packer, CS.cruise_btns, CS.button_counter + 1, das_bus, resume=True))

    # HUD alerts
    if self.frame % 25 == 0:
      if CS.lkas_car_model != -1:
        can_sends.append(chryslercan.create_lkas_hud(self.packer, self.CP, lkas_active, CC.hudControl.visualAlert,
                                                     self.hud_count, CS.lkas_car_model, CS.auto_high_beam, self.mads))
        self.hud_count += 1

    # steering
    if self.frame % self.params.STEER_STEP == 0:

      # TODO: can we make this more sane? why is it different for all the cars?
      lkas_control_bit = self.lkas_control_bit_prev
      if self.CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED or self.CP.carFingerprint in RAM_DT:
        lkas_control_bit = CarControllerExt.get_lkas_control_bit(self, CS, CC, lkas_control_bit)
      elif CS.out.vEgo > self.CP.minSteerSpeed:
        lkas_control_bit = True
      elif self.CP.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 3.0):
          lkas_control_bit = False
      elif self.CP.carFingerprint in RAM_CARS:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 0.5):
          lkas_control_bit = False
      elif self.CP.carFingerprint in CUSW_CARS:
        if CS.out.vEgo < (self.CP.minSteerSpeed - 2.0):
          lkas_control_bit = False

      # EPS faults if LKAS re-enables too quickly
      lkas_control_bit = lkas_control_bit and (self.frame - self.last_lkas_falling_edge > 200)

      if not lkas_control_bit and self.lkas_control_bit_prev:
        self.last_lkas_falling_edge = self.frame
      self.lkas_control_bit_prev = lkas_control_bit

      # steer torque
      new_torque = int(round(CC.actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_meas_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorqueEps, self.params)
      if not lkas_active or not lkas_control_bit:
        apply_torque = 0
      self.apply_torque_last = apply_torque

      can_sends.append(chryslercan.create_lkas_command(self.packer, self.CP, int(apply_torque), lkas_control_bit))

    if self.frame % 10 == 0 and self.CP.carFingerprint not in (RAM_CARS | CUSW_CARS):
      can_sends.append(MadsCarController.create_lkas_heartbit(self.packer, CS.lkas_heartbit, self.mads))

    # Intelligent Cruise Button Management
    can_sends.extend(IntelligentCruiseButtonManagementInterface.update(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame))

    if self.CP.openpilotLongitudinalControl:
      can_sends.extend(self._long_control_messages(CC, CS))

    self.frame += 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.accel = self.accel

    return new_actuators, can_sends

  def _limit_torque_rise(self, target, v_ego):
    """Limit how fast the DAS_3 torque request rises, per DAS_3 frame. Decreases pass through.

    The ramp starts from the last value we seeded: in brake mode that is the zero-accel hold torque at
    the current speed (torque_base), not the -80 Nm BRAKE_TORQUE actually sent, so the first frame after
    brake mode is the hold torque plus one step. After a disengage or a gas override (torque_last is
    None) the ECM was not following our number, so start from the hold torque at this speed rather than
    the parked 0 / -90 Nm, which would sag the truck for about a second. The limit only counts above
    base(vEgo): a request that fell into the coast zone (below the hold torque) recovers to the hold
    torque at once and then rises at 5 Nm per frame.
    """
    p = CarControllerParams
    if self.torque_last is None:
      torque = min(target, torque_base(v_ego))
    else:
      # The limit only applies above the hold torque: coming back from the coast floor (or a lower
      # request) jumps to base(vEgo) and rises 5 Nm per frame above that.
      torque = min(target, max(self.torque_last, torque_base(v_ego)) + p.TORQUE_RISE_RATE * DAS_3_DT)
    self.torque_last = torque
    return torque

  def _drag_window_torque(self, raw):
    """Ram HD, vEgo >= DRAG_MIN_SPEED, not in brake mode: keep the DAS_3 torque request out of the cliff.

    The ECM follows the request 1:1 above about -8 Nm and falls to engine drag (about -125 Nm) over the
    next ~25 Nm, so a request in between flips the truck between the two. raw is base + gain * accel.
    Enter the drag state at raw <= DRAG_ENTER_TORQUE and send COAST_TORQUE_FLOOR; leave it at
    raw >= DRAG_EXIT_TORQUE once it has lasted DRAG_MIN_DWELL. Outside drag never request below
    DRAG_WINDOW_FLOOR. No ramp into drag.
    """
    p = CarControllerParams
    if self.drag:
      if raw >= p.DRAG_EXIT_TORQUE and (self.frame - self.drag_frame) * DT_CTRL >= p.DRAG_MIN_DWELL:
        self.drag = False
    elif raw <= p.DRAG_ENTER_TORQUE:
      self.drag = True
      self.drag_frame = self.frame
    return p.COAST_TORQUE_FLOOR if self.drag else max(raw, p.DRAG_WINDOW_FLOOR)

  def _long_control_messages(self, CC, CS):
    p = CarControllerParams
    gas_override = CS.out.gasPressed and CC.enabled and not CS.out.brakePressed
    # No low-speed handback: the friction brake request stays active down to and at standstill.
    # ACC_STANDSTILL and ACC_GO are never sent (create_das_3 always packs them as 0).
    ramp = False
    if gas_override:
      # ACC stays engaged. The request parks near -90 Nm and the max / fuel-shutoff
      # bits drop, so the ECM follows the pedal instead of our torque number.
      self.accel = 0.0
      active = True
      braking = False
      torque = p.GAS_OVERRIDE_TORQUE
      decel = p.INACTIVE_DECEL
      torque_max = False
      fuel_shutoff = False
      gr_max = 0
      # The ECM follows the pedal, not this number, so there is nothing to ramp from.
      self.torque_last = None
      self.brake_mode = False
      self.stop_hold = False
      self.drag = False
    elif (not CC.longActive) or CS.out.brakePressed:
      self.accel = 0.0
      active = False
      braking = False
      torque = 0.0
      decel = p.INACTIVE_DECEL
      torque_max = False
      fuel_shutoff = False
      gr_max = 0
      self.torque_last = None
      self.brake_mode = False
      self.stop_hold = False
      self.drag = False
    else:
      accel = min(max(float(CC.actuators.accel), p.ACCEL_MIN), p.ACCEL_MAX)
      stopping = CC.actuators.longControlState == LongCtrlState.stopping
      v_ego = CS.out.vEgo
      # Stop hold: latched once the truck is actually stopped (vEgo < STOP_HOLD_ENTER_SPEED) while
      # LongControl is stopping or the friction brake is already on. It is kept until the planner asks
      # to drive off (not stopping and accel >= STOP_HOLD_RELEASE_ACCEL), or the truck is rolling above
      # STOP_HOLD_EXIT_SPEED, then the brake logic below takes over.
      if self.stop_hold:
        if v_ego > p.STOP_HOLD_EXIT_SPEED or (not stopping and accel >= p.STOP_HOLD_RELEASE_ACCEL):
          self.stop_hold = False
      elif (stopping or self.brake_mode) and v_ego < p.STOP_HOLD_ENTER_SPEED:
        self.stop_hold = True
      # Below LOW_SPEED_BRAKE_SPEED, once the friction brake is on, the -0.3 coast exit does not apply:
      # the engine idles at about +50 Nm there and cannot slow the truck, so releasing the brake lets
      # it creep (route 15, 12:40:48). Only a drive-off request (accel >= STOP_HOLD_RELEASE_ACCEL)
      # releases it.
      low_speed = v_ego < p.LOW_SPEED_BRAKE_SPEED
      if self.stop_hold:
        # Firm hold, ramped in slowly from the decel being applied (never positive).
        prev = self.accel if self.brake_mode else min(accel, p.STOPPING_BRAKE_ACCEL)
        accel = max(p.STOP_HOLD_DECEL, min(prev, p.STOPPING_BRAKE_ACCEL) - p.STOP_HOLD_JERK * DT_CTRL)
        braking = True
      elif stopping:
        accel = min(accel, p.STOPPING_BRAKE_ACCEL)
        braking = True
      elif self.brake_mode:
        braking = accel < (p.STOP_HOLD_RELEASE_ACCEL if low_speed else p.BRAKE_EXIT_ACCEL)
      else:
        braking = accel <= p.BRAKE_ENTER_ACCEL
      if braking and low_speed and not self.stop_hold:
        # While rolling, the brake request follows the planner but never eases toward 0: at least
        # LOW_SPEED_BRAKE_DECEL so the pressure does not go to 0 before the stop. No step to the hold.
        accel = min(accel, p.LOW_SPEED_BRAKE_DECEL)
      self.brake_mode = braking
      self.accel = accel
      active = True
      torque_max = True
      fuel_shutoff = True
      if braking:
        # Stock keeps about -80 Nm of engine request while ACC_DECEL is active.
        torque = p.BRAKE_TORQUE
        # Inside the hysteresis band the request can be above 0, which the safety rejects as ACC_DECEL.
        decel = min(self.accel, 0.0)
        gr_max = 4 if self.accel <= p.HARD_BRAKE_DECEL else 0
        # Leaving brake mode ramps up from the hold torque at this speed, not from BRAKE_TORQUE.
        self.torque_last = torque_base(CS.out.vEgo)
        self.drag = False
      else:
        torque = torque_base(CS.out.vEgo) + torque_gain(CS.out.vEgo) * accel
        if self.CP.carFingerprint in RAM_HD and v_ego >= p.DRAG_MIN_SPEED:
          torque = self._drag_window_torque(torque)
        else:
          self.drag = False
        # Coast zone: no friction brake, the request just falls toward the coast floor.
        torque = min(max(torque, p.COAST_TORQUE_FLOOR), p.MAX_TORQUE_CMD)
        decel = p.INACTIVE_DECEL
        gr_max = 0
        ramp = True

    sends = []
    # DAS_3 and DAS_5 are 50 Hz on this truck. DAS_3's counter is the real one.
    if self.frame % 2 == 0:
      if ramp:
        torque = self._limit_torque_rise(torque, CS.out.vEgo)
      sends.append(chryslercan.create_das_3(self.packer, active, torque, decel, braking,
                                            torque_max, fuel_shutoff, gr_max, CS.stock_acc_available))
      sends.append(chryslercan.create_das_5(self.packer, CS.out.vEgo))
    # DAS_4 was ~17 Hz in the log. 10 Hz is enough for the set-speed display.
    if self.frame % 10 == 0:
      # 2020 HD ACC_STATE: 0 off, 3 available, 4 engaged.
      if active:
        acc_state = 4
      elif CC.enabled:
        acc_state = 3
      else:
        acc_state = 0
      sends.append(chryslercan.create_das_4(self.packer, acc_state, CC.hudControl.setSpeed))
    return sends
