from collections import deque

import numpy as np

from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.ram_hd_blinker import RamHdAutoBlinker
from opendbc.car.chrysler.ram_hd_radar_spoof import (
  SpoofMemory, StockAccManager, driver_button_pressed, mirror_frames, parse_das3, parse_das4, spoof_active,
)
from opendbc.car.chrysler.values import RAM_DT, RAM_HD, RAM_CARS, CUSW_CARS, CarControllerParams, ChryslerFlags
from opendbc.car.carlog import carlog
from opendbc.car.chrysler.wp_board import board_compatible, in_forward_shifter, spoof_requested
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.sunnypilot.car.chrysler.carcontroller_ext import CarControllerExt
from opendbc.sunnypilot.car.chrysler.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.chrysler.mads import MadsCarController
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP

LongCtrlState = structs.CarControl.Actuators.LongControlState

DAS_3_DT = 2 * DT_CTRL  # DAS_3 is sent every other control frame (50 Hz)

# Ram HD lane-keep icon: steering saturation, the same test openpilot's lateral controller uses for its
# steer-saturated alert (latcontrol.py _check_saturation): torque request at the limit, above 10 m/s, not
# limited by the car's torque limits and no driver torque, held for CP.steerLimitTimer.
LAT_SAT_MIN_SPEED = 10.0  # m/s, latcontrol sat_check_min_speed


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
    # Ram HD lane-keep icon: saturation timer (s) and the side of the last saturated request (+1 left, -1 right).
    self.lat_sat_time = 0.0
    self.lat_sat_dir = 0
    # Auto-confirmed lane change: two single-frame 0x318 left pulses.
    self.ram_hd_auto_blinker = RamHdAutoBlinker()
    # Radar spoof: 1:1 ESP/ECM copies to bus 2, plus stock-ACC engage / gap / set-speed pulses.
    self.spoof_mem = SpoofMemory()
    self.stock_acc_mgr = StockAccManager()
    self.spoof_gave_up_logged = False

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.params = CarControllerParams(CP)
    self.accel = 0.0
    # Last DAS_3 torque we sent while openpilot long is driving it. None when there is nothing to ramp from.
    self.torque_last = None
    # True while the friction brake request is on. Entered at BRAKE_ENTER_ACCEL (-0.7), left at BRAKE_EXIT_ACCEL (-0.3).
    self.brake_mode = False
    # Ram HD no-lead overspeed brake: the ACC_DECEL being ramped toward the request, None when not ramping.
    self.decel_ramp = None
    # True while holding a stop: the friction brake stays on at STOP_HOLD_DECEL until driving off.
    self.stop_hold = False
    # Ram HD drag-state torque window (see DRAG_* in values.py). True while the coast request is pinned
    # at COAST_TORQUE_FLOOR; drag_frame is the controller frame it was entered on (for the minimum dwell).
    self.drag = False
    self.drag_frame = 0
    # Controller frame of the last window exit (for the lead re-entry lockout), and True while the request is
    # ramping up from DRAG_WINDOW_FLOOR after such an exit (see _limit_torque_rise).
    self.drag_exit_frame = -10**9
    self.drag_exit_ramp = False
    # aEgo low-passed (DRAG_AEGO_FILTER_TAU) for the no-lead drag release; None until first use.
    self.a_ego_filt = None
    # Ram HD creep governor (see CREEP_GOV_* in values.py). gov: governing a creep out of the hold behind a lead.
    # gov_released: the fallback has dropped the request (the ESP held the truck at a ~0 request); gov_fallback:
    # the fallback has fired at least once this creep. gov_still: s at a ~0 request with no motion.
    self.gov = False
    self.gov_released = False
    self.gov_fallback = False
    self.gov_still = 0.0
    self.gov_ref = 0.0
    # Lead distance low-passed (CREEP_GOV_GAP_TAU), None without a lead; raw distances over the hold.
    self.gap_filt = None
    self.hold_gaps = deque(maxlen=round(CarControllerParams.CREEP_GOV_REF_TIME / DT_CTRL))
    # Frames in a row with the lead accelerating at or above LEAD_LAUNCH_ACCEL.
    self.lead_go_frames = 0
    # Frames in a row without a lead.
    self.lead_lost_frames = 0

  def update(self, CC, CC_SP, CS, now_nanos):
    MadsCarController.update_mads(self, CC, CC_SP, CS)
    can_sends = []

    lkas_active = CC.latActive and self.lkas_control_bit_prev

    # cruise buttons
    if self.CP.openpilotLongitudinalControl and self.CP.carFingerprint in RAM_HD:
      # The panda does not forward the wheel buttons to the stock ACC module (DASM, bus 2) in this mode.
      # Re-send every real frame with SET cleared, so the driver's Set+/Set-/Resume cannot engage stock
      # ACC. Cancel, on/off and distance pass. Radar spoof may put a single SET/ACCEL/distance pulse
      # back on a copy so stock ACC can run for DAS_4 lead distance. Nothing here is sent on bus 0.
      spoof = spoof_active(self.CP)
      cancel = CC.cruiseControl.cancel or (CS.stock_acc_active and not spoof)
      inject = None
      if spoof:
        if CC.cruiseControl.cancel or not CS.out.cruiseState.available:
          self.stock_acc_mgr.discard_pulse()
        if not (CC.enabled and CC.longActive):
          self.stock_acc_mgr.reset_engagement()
          self.spoof_gave_up_logged = False
        elif CS.cruise_button_frames and not CC.cruiseControl.cancel:
          now = self.frame * DT_CTRL
          das4 = parse_das4(getattr(CS, "spoof_das4_dat", None))
          inject = self.stock_acc_mgr.update(
            now, True, bool(CS.out.cruiseState.available),
            das4, CS.out.vEgo, float(CC.hudControl.setSpeed),
          )
          if self.stock_acc_mgr.gave_up and not self.spoof_gave_up_logged:
            carlog.warning("Ram HD radar spoof: stopped trying to engage stock ACC this engagement")
            self.spoof_gave_up_logged = True
      for real in CS.cruise_button_frames:
        # Hold an injected pulse for 3 mirrored frames. A driver press or cancel drops the
        # rest of the pulse instead of resuming it after release.
        frame_inject = None
        if CC.cruiseControl.cancel or driver_button_pressed(real):
          self.stock_acc_mgr.discard_pulse()
        elif (inject and any(inject.values()) and self.stock_acc_mgr.hold_left > 0):
          frame_inject = inject
          self.stock_acc_mgr.consume_injected_frame()
        can_sends.append(chryslercan.create_cruise_buttons_mirror(
          self.packer, CS.cruise_btns, 2, real, cancel, frame_inject))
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
        ram_hd_state = self._ram_hd_lkas_hud_state(CC, CS, lkas_active) if self.CP.carFingerprint in RAM_HD else "off"
        can_sends.append(chryslercan.create_lkas_hud(self.packer, self.CP, lkas_active, CC.hudControl.visualAlert,
                                                     self.hud_count, CS.lkas_car_model, CS.auto_high_beam, self.mads,
                                                     ram_hd_state))
        self.hud_count += 1

    # steering
    if self.frame % self.params.STEER_STEP == 0:

      # TODO: can we make this more sane? why is it different for all the cars?
      lkas_control_bit = self.lkas_control_bit_prev
      if self.CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED or self.CP.carFingerprint in RAM_DT:
        lkas_control_bit = CarControllerExt.get_lkas_control_bit(self, CS, CC, lkas_control_bit, CC_SP, now_nanos)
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

      if self.CP.carFingerprint in RAM_HD:
        self._update_lat_saturation(CC, CS, lkas_active and lkas_control_bit, apply_torque)

      wp_spoof_req = self._ram_hd_wp_spoof_req(CC, CC_SP, CS, now_nanos)
      can_sends.append(chryslercan.create_lkas_command(self.packer, self.CP, int(apply_torque), lkas_control_bit, wp_spoof_req))

    if self.frame % 10 == 0 and self.CP.carFingerprint not in (RAM_CARS | CUSW_CARS):
      can_sends.append(MadsCarController.create_lkas_heartbit(self.packer, CS.lkas_heartbit, self.mads))

    # Intelligent Cruise Button Management
    can_sends.extend(IntelligentCruiseButtonManagementInterface.update_icbm(self, CS, CC_SP, self.packer, self.frame, self.last_button_frame))

    if self.CP.openpilotLongitudinalControl:
      can_sends.extend(self._long_control_messages(CC, CC_SP, CS))

    can_sends.extend(self._ram_hd_auto_blinker(CC, CS, now_nanos))

    # Radar spoof copies: always in Ram HD long, including disengaged, 1:1 with received bus-0 frames.
    # Stall risk: if this loop stops, the DASM loses ESP/ECM because panda no longer forwards them.
    if spoof_active(self.CP):
      das3 = parse_das3(getattr(CS, "spoof_das3_dat", None))
      can_sends.extend(mirror_frames(getattr(CS, "spoof_bus0_frames", []), das3, self.spoof_mem))

    self.frame += 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.accel = self.accel

    return new_actuators, can_sends

  def _ram_hd_wp_spoof_req(self, CC, CC_SP, CS, now_nanos):
    """Request the WP speed spoof only on a Ram HD with a fresh 0xA5 board."""
    if self.CP.carFingerprint not in RAM_HD:
      return False
    if not (self.CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED):
      return False
    if not spoof_requested(CC, CC_SP):
      return False
    # Drop the request out of drive so the board ramps down. Resume on drive/low/manual.
    if not in_forward_shifter(CS.out.gearShifter, getattr(CS, "gear_state", None)):
      return False
    return board_compatible(getattr(CS, "wp_board_dat", None), getattr(CS, "wp_board_nanos", 0), now_nanos)

  def _ram_hd_auto_blinker(self, CC, CS, now_nanos):
    """Append at most one 0x318 frame. Does not touch LKAS/DAS output."""
    if self.CP.carFingerprint not in RAM_HD:
      self.ram_hd_auto_blinker.reset()
      return []

    # controlsd sets CC.leftBlinker only once the lane change has started on Ram HD.
    # Manual stalk lane changes already have live stalk bits set, so TX is skipped.
    request = bool(CC.latActive and CC.longActive and CC.leftBlinker and
                   not CS.out.leftBlinker and not CS.out.rightBlinker and
                   not CS.out.brakePressed)
    return self.ram_hd_auto_blinker.update(
      request, CS.steering_levers_dat, CS.steering_levers_nanos, now_nanos, CS.out.brakePressed)

  def _update_lat_saturation(self, CC, CS, steering, apply_torque):
    """Ram HD lane-keep icon: openpilot's steer-saturated test, run on what the car code sees.

    Saturated: the torque request is at the limit (|torque| within 1e-3 of 1), above LAT_SAT_MIN_SPEED, the
    torque we send is not being held back by the torque limits (within 1e-2 of the request, as controlsd's
    steer_limited_by_safety) and the driver is not steering. The timer counts up while saturated and down
    otherwise, clipped to CP.steerLimitTimer, and reports saturation once it is full (as latcontrol).
    """
    torque = CC.actuators.torque
    sat = (steering and abs(torque) >= 1.0 - 1e-3 and CS.out.vEgo > LAT_SAT_MIN_SPEED and not CS.out.steeringPressed
           and abs(torque - apply_torque / self.params.STEER_MAX) <= 1e-2)
    if sat:
      self.lat_sat_dir = 1 if torque > 0 else -1
    dt = self.params.STEER_STEP * DT_CTRL
    self.lat_sat_time = float(np.clip(self.lat_sat_time + (dt if sat else -dt), 0.0, self.CP.steerLimitTimer))

  def _ram_hd_lkas_hud_state(self, CC, CS, lkas_active):
    """Ram HD DAS_6 icon state: green steering, white ready (incl. below the steering speed, MADS paused,
    blinker, braking), orange while steering saturated, on the side the truck is drifting toward."""
    saturated = lkas_active and self.lat_sat_time > self.CP.steerLimitTimer - 1e-3
    # Saturated asking for more left (positive) torque: the truck is drifting right, toward the right line.
    drift_right = saturated and self.lat_sat_dir > 0
    drift_left = saturated and self.lat_sat_dir < 0
    ready = CC.latActive or CC.enabled or self.mads.paused or CS.out.cruiseState.available
    return chryslercan.ram_hd_lkas_hud_state(lkas_active, ready, drift_left, drift_right)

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
    elif self.drag_exit_ramp:
      # Just left the drag state through the window: rise from where _drag_window_torque seeded torque_last
      # (DRAG_WINDOW_FLOOR) at the same rate, instead of jumping to the hold torque. Back to the normal rule
      # once the request is reached or the ramp passes the hold torque (where both rules agree).
      torque = min(target, self.torque_last + p.TORQUE_RISE_RATE * DAS_3_DT)
      if torque >= target or torque >= torque_base(v_ego):
        self.drag_exit_ramp = False
    else:
      # The limit only applies above the hold torque: coming back from the coast floor (or a lower
      # request) jumps to base(vEgo) and rises 5 Nm per frame above that.
      torque = min(target, max(self.torque_last, torque_base(v_ego)) + p.TORQUE_RISE_RATE * DAS_3_DT)
    self.torque_last = torque
    return torque

  def _leave_drag(self):
    """Leave the drag state through the window: remember when (lead lockout) and ramp the request up from
    DRAG_WINDOW_FLOOR (-8 Nm, where the ECM follows the request again) instead of jumping to it."""
    self.drag = False
    self.drag_exit_frame = self.frame
    if self.torque_last is not None:
      self.torque_last = CarControllerParams.DRAG_WINDOW_FLOOR
      self.drag_exit_ramp = True

  def _drag_window_torque(self, raw, accel, v_ego, a_ego, set_speed, lead):
    """Ram HD, vEgo >= DRAG_MIN_SPEED, not in brake mode: keep the DAS_3 torque request out of the cliff.

    The ECM follows the request 1:1 above about -8 Nm and falls to engine drag (about -125 Nm) over the
    next ~25 Nm, so a request in between flips the truck between the two. raw is base + gain * accel.
    In drag the request is COAST_TORQUE_FLOOR; out of drag it is never below DRAG_WINDOW_FLOOR.

    No lead (leadVisible False) and a set speed known: overspeed = v_ego - set_speed decides.
    Enter at overspeed >= DRAG_ENTER_OVERSPEED with raw <= DRAG_WINDOW_FLOOR; hold; release at overspeed <=
    DRAG_RELEASE_OVERSPEED while decelerating (filtered aEgo < 0), at or below the set speed regardless, or at
    raw >= DRAG_EXIT_TORQUE once DRAG_MIN_DWELL has passed. Less than 3 mph over: only the -8 floor, never drag.
    With a lead (or no set speed): enter at raw <= DRAG_ENTER_TORQUE, but not within DRAG_LEAD_LOCKOUT s of an
    exit unless accel <= DRAG_LOCKOUT_ACCEL; leave at raw >= DRAG_EXIT_TORQUE after DRAG_MIN_DWELL.
    No ramp into drag; the ramp out is in _limit_torque_rise.
    """
    p = CarControllerParams
    no_lead = (not lead) and set_speed > 0.0
    over = v_ego - set_speed
    if self.drag:
      dwell_ok = (self.frame - self.drag_frame) * DT_CTRL >= p.DRAG_MIN_DWELL
      release = no_lead and (over <= 0.0 or (over <= p.DRAG_RELEASE_OVERSPEED and a_ego < 0.0))
      if release or (raw >= p.DRAG_EXIT_TORQUE and dwell_ok):
        self._leave_drag()
    else:
      if no_lead:
        enter = over >= p.DRAG_ENTER_OVERSPEED and raw <= p.DRAG_WINDOW_FLOOR
      else:
        locked = (self.frame - self.drag_exit_frame) * DT_CTRL < p.DRAG_LEAD_LOCKOUT and accel > p.DRAG_LOCKOUT_ACCEL
        enter = raw <= p.DRAG_ENTER_TORQUE and not locked
      if enter:
        self.drag = True
        self.drag_frame = self.frame
        self.drag_exit_ramp = False
    return p.COAST_TORQUE_FLOOR if self.drag else max(raw, p.DRAG_WINDOW_FLOOR)

  def _reset_gov(self):
    self.gov = False
    self.gov_released = False
    self.gov_fallback = False
    self.gov_still = 0.0

  def _gov_cap(self):
    """Uncapped and capped creep speed limit (m/s) from the lead distance gained since the stop."""
    p = CarControllerParams
    raw = p.CREEP_GOV_SLOPE * (self.gap_filt - self.gov_ref)
    return raw, min(max(raw, p.CREEP_GOV_VMIN), p.CREEP_GOV_VMAX)

  def _gov_step(self, accel, v_ego):
    """One frame of the creep governor. Returns (braking, accel).

    Ride request clip(K * (v_cap - vEgo), STOP_HOLD_DECEL, 0) (or the planner's request if lower), rate-limited at
    CREEP_GOV_RATE. Real braking (planner at or below BRAKE_ENTER_ACCEL, or deeper than the current request by more
    than CREEP_GOV_BRAKE_MARGIN) is applied at once. Fallback: CREEP_GOV_STILL_TIME at a ~0 request with no motion
    releases the request; it is re-applied once rolling at CREEP_GOV_REAPPLY_SPEED near the cap.
    """
    p = CarControllerParams
    _, v_cap = self._gov_cap()
    g = min(max(p.CREEP_GOV_K * (v_cap - v_ego), p.STOP_HOLD_DECEL), 0.0)
    target = min(g, accel)
    prev = 0.0 if self.gov_released else self.accel
    real = accel <= p.BRAKE_ENTER_ACCEL or accel < prev - p.CREEP_GOV_BRAKE_MARGIN
    step = p.CREEP_GOV_RATE * DT_CTRL
    if self.gov_released:
      if real:
        self.gov_released = False
        return True, min(accel, 0.0)
      if v_ego >= p.CREEP_GOV_REAPPLY_SPEED and v_ego >= v_cap - p.CREEP_GOV_REAPPLY_MARGIN:
        self.gov_released = False
        return True, max(target, -step)
      return False, accel
    if real:
      out = min(accel, 0.0)
    else:
      out = min(max(target, prev - step), prev + step)
    if v_ego >= p.CREEP_GOV_MOTION_SPEED:
      self.gov_still = 0.0
    elif out >= p.CREEP_GOV_NEAR_ZERO:
      self.gov_still += DT_CTRL
    release = self.gov_still >= p.CREEP_GOV_STILL_TIME - 1e-6
    if self.gov_fallback and not real and g >= 0.0 and out >= p.CREEP_GOV_NEAR_ZERO and \
       v_ego < v_cap - p.CREEP_GOV_RELEASE_MARGIN:
      release = True
    if release:
      self.gov_released = True
      self.gov_fallback = True
      self.gov_still = 0.0
      return False, accel
    return True, out

  def _long_control_messages(self, CC, CC_SP, CS):
    p = CarControllerParams
    gas_override = CS.out.gasPressed and CC.enabled and not CS.out.brakePressed
    # aEgo low-pass for the no-lead drag release (every frame, so it is warm when the drag state needs it).
    if self.a_ego_filt is None:
      self.a_ego_filt = CS.out.aEgo
    else:
      self.a_ego_filt += (CS.out.aEgo - self.a_ego_filt) * DT_CTRL / (CarControllerParams.DRAG_AEGO_FILTER_TAU + DT_CTRL)
    # Lead tracking for the creep governor (every frame, so the filter and the launch counter are warm).
    lead = CC_SP.leadOne
    lead_ok = bool(lead.status)
    if lead_ok:
      d_rel = float(lead.dRel)
      if self.gap_filt is None or self.lead_lost_frames * DT_CTRL >= p.CREEP_GOV_LEAD_LOST_TIME - 1e-6:
        self.gap_filt = d_rel
      else:
        self.gap_filt += (d_rel - self.gap_filt) * DT_CTRL / (p.CREEP_GOV_GAP_TAU + DT_CTRL)
      if self.stop_hold:
        self.hold_gaps.append(d_rel)
      self.lead_lost_frames = 0
    else:
      # A short lead dropout keeps the last distance (the governor stays on); see CREEP_GOV_LEAD_LOST_TIME.
      self.lead_lost_frames += 1
    self.lead_go_frames = self.lead_go_frames + 1 if (lead_ok and lead.aLeadK >= p.LEAD_LAUNCH_ACCEL) else 0
    lead_go = self.lead_go_frames * DT_CTRL >= p.LEAD_LAUNCH_TIME - 1e-6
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
      self._reset_gov()
      self.drag = False
      self.drag_exit_ramp = False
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
      self._reset_gov()
      self.drag = False
      self.drag_exit_ramp = False
    else:
      accel = min(max(float(CC.actuators.accel), p.ACCEL_MIN), p.ACCEL_MAX)
      stopping = CC.actuators.longControlState == LongCtrlState.stopping
      v_ego = CS.out.vEgo
      # Stop hold: latched once the truck is actually stopped (vEgo < STOP_HOLD_ENTER_SPEED) while
      # LongControl is stopping or the friction brake is already on. It is kept until the planner asks
      # to drive off (not stopping and accel >= STOP_HOLD_RELEASE_ACCEL), or the truck is rolling above
      # STOP_HOLD_EXIT_SPEED, then the brake logic below takes over.
      # Creep governor exits. A real launch (lead_go), a lead lost for CREEP_GOV_LEAD_LOST_TIME, the lead ~7.5 m
      # further away than at the stop (uncapped v_cap >= LOW_SPEED_BRAKE_SPEED) or rolling above
      # LOW_SPEED_BRAKE_SPEED: normal release (brake mode off, like the release from the hold). Stopping: the
      # stopping logic below, at once (the hold then ramps back in from there at STOP_HOLD_JERK).
      if self.gov:
        if stopping:
          self._reset_gov()
          self.brake_mode = True
        elif (lead_go or self.lead_lost_frames * DT_CTRL >= p.CREEP_GOV_LEAD_LOST_TIME - 1e-6 or
              v_ego > p.LOW_SPEED_BRAKE_SPEED or self._gov_cap()[0] >= p.LOW_SPEED_BRAKE_SPEED):
          self._reset_gov()
          self.brake_mode = False
      if self.stop_hold:
        if v_ego > p.STOP_HOLD_EXIT_SPEED:
          self.stop_hold = False
        elif not stopping and accel >= p.STOP_HOLD_RELEASE_ACCEL:
          self.stop_hold = False
          # Drive-off behind a lead that is not a real launch: govern the creep instead of releasing.
          if self.CP.carFingerprint in RAM_HD and lead_ok and not lead_go:
            self._reset_gov()
            self.gov = True
            self.gov_ref = sum(self.hold_gaps) / len(self.hold_gaps) if len(self.hold_gaps) else self.gap_filt
            self.accel = max(self.accel if self.brake_mode else 0.0, p.CREEP_GOV_START_DECEL)
            self.brake_mode = True
      elif (stopping or (self.brake_mode and not self.gov)) and v_ego < p.STOP_HOLD_ENTER_SPEED:
        self.stop_hold = True
        self.hold_gaps.clear()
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
      elif self.gov:
        braking, accel = self._gov_step(accel, v_ego)
      elif stopping:
        accel = min(accel, p.STOPPING_BRAKE_ACCEL)
        braking = True
      elif self.brake_mode:
        braking = accel < (p.STOP_HOLD_RELEASE_ACCEL if low_speed else p.BRAKE_EXIT_ACCEL)
      else:
        braking = accel <= p.BRAKE_ENTER_ACCEL
      if braking and low_speed and not self.stop_hold and not self.gov:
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
        # Ram HD: ramp ACC_DECEL from the measured decel. No-lead overspeed keeps the 0.4 m/s^3 ramp.
        # A mild lead entry ramps at 1.5 m/s^3 from the brake-entry threshold, not from aEgo.
        # Command <= -1.2, plan <= -1.0, stopping, FCW and the stop hold bypass the ramp.
        set_speed = CC.hudControl.setSpeed
        fcw = bool(getattr(CC_SP, "fcw", False))
        a_target = float(getattr(CC_SP, "aTarget", 0.0))
        lead_ramp = (self.CP.carFingerprint in RAM_HD and CC.hudControl.leadVisible and
                     not stopping and not fcw and not self.stop_hold and not self.gov and
                     self.accel > p.LEAD_BRAKE_BYPASS_ACCEL and a_target > p.LEAD_BRAKE_BYPASS_PLAN)
        no_lead_ramp = (self.CP.carFingerprint in RAM_HD and not CC.hudControl.leadVisible and set_speed > 0.0 and
                        not stopping and not self.stop_hold and not self.gov and self.accel > p.NO_LEAD_BRAKE_BYPASS_ACCEL and
                        (self.decel_ramp is not None or v_ego - set_speed >= p.DRAG_ENTER_OVERSPEED))
        if lead_ramp or no_lead_ramp:
          if self.decel_ramp is None:
            if lead_ramp:
              self.decel_ramp = p.BRAKE_ENTER_ACCEL
            else:
              self.decel_ramp = min(max(self.a_ego_filt, p.COAST_BRAKE_ACCEL), 0.0)
          jerk = p.LEAD_BRAKE_JERK if lead_ramp else p.NO_LEAD_BRAKE_JERK
          step = jerk * DT_CTRL
          self.decel_ramp = float(np.clip(decel, self.decel_ramp - step, self.decel_ramp + step))
          decel = self.decel_ramp
        else:
          self.decel_ramp = None
        gr_max = 4 if self.accel <= p.HARD_BRAKE_DECEL else 0
        # Leaving brake mode ramps up from the hold torque at this speed, not from BRAKE_TORQUE.
        self.torque_last = torque_base(CS.out.vEgo)
        self.drag = False
        self.drag_exit_ramp = False
      else:
        self.decel_ramp = None
        torque = torque_base(CS.out.vEgo) + torque_gain(CS.out.vEgo) * accel
        if self.CP.carFingerprint in RAM_HD and v_ego >= p.DRAG_MIN_SPEED:
          # irrelevantLead is the far-cruise gate. False keeps today's leadVisible drag behavior.
          lead_for_drag = CC.hudControl.leadVisible and not CC_SP.irrelevantLead
          torque = self._drag_window_torque(torque, accel, v_ego, self.a_ego_filt, CC.hudControl.setSpeed,
                                            lead_for_drag)
        else:
          self.drag = False
          self.drag_exit_ramp = False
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
      icon = None
      if self.CP.carFingerprint in RAM_HD:
        # Ram HD (openpilot long only, this path): the cluster ACC icon. Ready = ACC main on (as stock) or openpilot
        # enabled; ACC_STATE follows the icon.
        ready = CC.enabled or CS.stock_acc_available
        icon = chryslercan.das_4_icon(active, ready, CC.hudControl.leadDistanceBars)
        acc_state = 4 if active else (3 if ready else 0)
      elif active:
        acc_state = 4
      elif CC.enabled:
        acc_state = 3
      else:
        acc_state = 0
      sends.append(chryslercan.create_das_4(self.packer, acc_state, CC.hudControl.setSpeed, icon))
    return sends
