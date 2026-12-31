from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.crc import CRC8J1850
from opendbc.car.chrysler.values import CUSW_CARS, RAM_CARS, RAM_HD, CarControllerParams


def _display_speed(set_speed, conversion):
  return int(max(0, min(250, round(set_speed * conversion))))

VisualAlert = structs.CarControl.HUDControl.VisualAlert


# Ram HD DAS_6 as the DASM sends it for its own LaneSense (Dec 1 capture), by state:
# (CAR_MODEL = byte 1, the LaneSense state code; LKAS_STATUS = byte 4; LKAS_LEVEL = byte 6; LKAS_DISABLED).
# Bytes 0, 2, 3 and 5 (apart from AUTO_HIGH_BEAM_ON) are always 0 on this truck.
RAM_HD_LKAS_HUD = {
  "off": (0x01, 0x83, 0, 1),          # 00 01 00 00 83 00 00 01
  "white": (0x04, 0x87, 1, 0),        # 00 04 00 00 87 00 01 00  on, not steering
  "green": (0x03, 0x87, 2, 0),        # 00 03 00 00 87 00 02 00  steering (lines tracked)
  "orange_left": (0x09, 0x87, 3, 0),  # 00 09 00 00 87 00 03 00  left line close
  "orange_right": (0x0A, 0x87, 3, 0), # 00 0a 00 00 87 00 03 00  right line close
}


def ram_hd_lkas_hud_state(lkas_active, ready, drift_left, drift_right):
  """Ram HD lane-keep icon: green while steering, orange (side) while steering at the torque limit and
  drifting toward that line, white while lateral is ready but not steering, otherwise off."""
  if lkas_active:
    if drift_left:
      return "orange_left"
    if drift_right:
      return "orange_right"
    return "green"
  return "white" if ready else "off"


def create_lkas_hud(packer, CP, lkas_active, hud_alert, hud_count, car_model, auto_high_beam, mads, ram_hd_state="off"):
  # LKAS_HUD - Controls what lane-keeping icon is displayed

  if CP.carFingerprint in RAM_HD:
    # The HD cluster only reads the DASM's own fields (byte 1 state code, byte 4, byte 6, LKAS_DISABLED);
    # the colour/lines/alerts fields below are never set by the DASM on this truck, so they stay 0.
    code, status, level, disabled = RAM_HD_LKAS_HUD[ram_hd_state]
    values = {
      "CAR_MODEL": code,
      "LKAS_STATUS": status,
      "LKAS_LEVEL": level,
      "LKAS_DISABLED": disabled,
      "AUTO_HIGH_BEAM_ON": auto_high_beam,
    }
    return packer.make_can_msg("DAS_6", 0, values)

  # == Color ==
  # 0 hidden?
  # 1 white
  # 2 green
  # 3 ldw

  # == Lines ==
  # 03 white Lines
  # 04 grey lines
  # 09 left lane close
  # 0A right lane close
  # 0B left Lane very close
  # 0C right Lane very close
  # 0D left lane cross
  # 0E right lane cross

  # == Alerts ==
  # 7 Normal
  # 6 lane departure place hands on wheel

  if mads.enable_mads:
    color = 2 if lkas_active else 1 if mads.paused else 0
  else:
    color = 2 if lkas_active else 1
  lines = 3 if lkas_active else 0
  alerts = 7 if lkas_active else 0

  if hud_count < (1 * 4):  # first 3 seconds, 4Hz
    alerts = 1

  if hud_alert in (VisualAlert.ldw, VisualAlert.steerRequired):
    color = 4
    lines = 0
    alerts = 6

  values = {
    "LKAS_ICON_COLOR": color,
    "CAR_MODEL": car_model,
    "LKAS_LANE_LINES": lines,
    "LKAS_ALERTS": alerts if CP.carFingerprint not in CUSW_CARS else 0,  # TODO: HUD behavior not yet understood for CUSW
  }

  if CP.carFingerprint in RAM_CARS:
    values['AUTO_HIGH_BEAM_ON'] = auto_high_beam

  return packer.make_can_msg("DAS_6", 0, values)


def create_lkas_command(packer, CP, apply_torque, lkas_control_bit, wp_spoof_req=False):
  # LKAS_COMMAND Lane-keeping signal to turn the wheel
  enabled_val = 2 if CP.carFingerprint in RAM_CARS else 1
  values = {
    "STEERING_TORQUE": apply_torque,
    "LKAS_CONTROL_BIT": enabled_val if lkas_control_bit else 0,
  }
  # Ram HD WP board: byte 4 bit 0. The board clears it before forwarding to the STOM.
  # Other Chrysler DBCs do not define this signal.
  if CP.carFingerprint in RAM_HD:
    values["WP_SPOOF_REQ"] = 1 if wp_spoof_req else 0
  return packer.make_can_msg("LKAS_COMMAND", 0, values)


def create_das_3(packer, acc_active, torque, decel, braking, torque_max=None, fuel_shutoff=None, gr_max_req=0, acc_available=False):
  # ENGINE_TORQUE_REQUEST is absolute Nm. It is negative while coasting and while braking.
  # ACC_DECEL uses 3.9943 m/s^2 (raw 4093) as the no-brake value.
  # torque_max and fuel_shutoff follow ACC_ACTIVE while we are commanding, and both drop
  # on a gas override (ACC stays active, the request sits near -90 Nm). ACC_STANDSTILL and ACC_GO are
  # always 0 (the panda rejects both): a stop is held with the friction brake request alone.
  # ACC_AVAILABLE tracks cruise main. The ECM ignores torque and decel when it is 0.
  if torque_max is None:
    torque_max = bool(acc_active)
  if fuel_shutoff is None:
    fuel_shutoff = bool(acc_active)
  values = {
    "ACC_ACTIVE": 1 if acc_active else 0,
    "ACC_AVAILABLE": 1 if acc_available else 0,
    "ACC_STANDSTILL": 0,
    "ACC_GO": 0,
    "ENGINE_TORQUE_REQUEST": torque,
    "ENGINE_TORQUE_REQUEST_MAX": 1 if torque_max else 0,
    "ACC_DECEL": decel,
    "ACC_DECEL_REQ": 1 if braking else 0,
    "DISABLE_FUEL_SHUTOFF": 1 if fuel_shutoff else 0,
    "GR_MAX_REQ": gr_max_req,
  }
  return packer.make_can_msg("DAS_3", 0, values)


def create_das_4(packer, acc_state, set_speed, icon=None):
  # Cluster set speed lives here. On the 2020 HD, ACC_STATE is 0 off, 3 available, 4 engaged.
  # FCW_BRAKE_DISABLED is 1 in every logged frame. FCW_BRAKE_ENABLED stays 0.
  values = {
    "ACC_STATE": acc_state,
    "ACC_SET_SPEED_KPH": _display_speed(set_speed, CV.MS_TO_KPH),
    "ACC_SET_SPEED_MPH": _display_speed(set_speed, CV.MS_TO_MPH),
    "FCW_BRAKE_ENABLED": 0,
    "FCW_BRAKE_DISABLED": 1,
  }
  if icon is not None:
    # Ram HD cluster ACC icon (byte 5 low nibble = ACC_HUD_MODE << 2 | ACC_DISTANCE_CONFIG_2), as the DASM sends it:
    # 1 off, 2 + i ready, 8 + i engaged without a lead (i = distance index 0-3). Byte 7 (SPEED_DIGITAL) is the lead
    # distance in m; the DASM sends 0xFE with no lead shown.
    values["ACC_HUD_MODE"] = icon >> 2
    values["ACC_DISTANCE_CONFIG_2"] = icon & 0x3
    values["SPEED_DIGITAL"] = 0xFE
  return packer.make_can_msg("DAS_4", 0, values)


def das_4_icon(engaged, ready, lead_distance_bars):
  """Ram HD DAS_4 byte 5 low nibble. openpilot personality bars 1/2/3 (aggressive/standard/relaxed) show 1/2/4
  bars: distance index i = 0/1/3 (index 2, three bars, is never shown)."""
  i = {1: 0, 2: 1, 3: 3}[min(max(int(lead_distance_bars), 1), 3)]
  if engaged:
    return 8 + i
  if ready:
    return 2 + i
  return 1


def create_das_5(packer, vehicle_speed):
  # Wheel torque is not an actuation path. Stock sends raw 0 (bytes 4-5 = 00 00).
  # SET_SPEED_KPH follows vehicle speed on this truck; the cruise set point is DAS_4.
  # FCW_STATE is 1 and FCW_DISTANCE is 3 in every logged frame. There is no Chrysler
  # CRC: the counter stays 0 and the last byte stays 0xFF.
  values = {
    "WHEEL_TORQUE_REQUEST": CarControllerParams.WHEEL_TORQUE_INACTIVE,
    "WHEEL_TORQUE_REQUEST_ACTIVE": 0,
    "FCW_STATE": 1,
    "FCW_DISTANCE": 3,
    "SET_SPEED_KPH": _display_speed(vehicle_speed, CV.MS_TO_KPH),
    "COUNTER": 0,
  }
  addr, dat, bus = packer.make_can_msg("DAS_5", 0, values)
  dat = bytearray(dat)
  dat[6] = 0
  dat[7] = 0xFF
  return addr, bytes(dat), bus


def create_cruise_buttons(packer, cruise_msg, frame, bus, cancel=False, resume=False, accel=False, decel=False):
  values = {
    "ACC_Cancel": cancel,
    "ACC_Resume": resume,
    "ACC_Accel": accel,
    "ACC_Decel": decel,
    "COUNTER": frame % 0x10,
  }
  return packer.make_can_msg(cruise_msg, bus, values)


# Every signal of the wheel-button message except CHECKSUM, which the packer recomputes. The two
# spare signals are the bits no button is known to use, so the copy keeps them as they were.
CRUISE_BUTTON_SIGNALS = ("ACC_Cancel", "ACC_Distance_Dec", "ACC_Accel", "ACC_Decel", "ACC_Resume", "Cruise_OnOff",
                         "ACC_OnOff", "ACC_Distance_Inc", "ACC_Buttons_Spare_5", "ACC_Buttons_Spare_9", "COUNTER")
# The buttons that engage stock ACC. They never reach the stock ACC module in the copy.
CRUISE_BUTTON_SET_SIGNALS = ("ACC_Accel", "ACC_Decel", "ACC_Resume")


def create_cruise_buttons_mirror(packer, cruise_msg, bus, real, cancel=False, inject=None):
  """Copy of a real wheel-button frame for the stock ACC module, with SET cleared (Ram HD long).

  The panda does not forward the wheel buttons to the stock module in this mode. `real` holds the
  signal values of one real frame, as parsed (CRUISE_BUTTON_SIGNALS). The copy keeps the real
  COUNTER, so the stock module sees the same counter sequence as the wheel module sends, and the
  checksum is computed over the copied bytes. ACC_Accel, ACC_Decel and ACC_Resume are cleared;
  ACC_Cancel is set when `cancel` is true (or already was). Every other bit is copied as is.

  `inject` may put a single SET / distance pulse back on this copy (radar spoof stock-ACC
  management). Driver SET bits stay cleared unless inject asks for that pulse.
  """
  values = {sig: real[sig] for sig in CRUISE_BUTTON_SIGNALS}
  for sig in CRUISE_BUTTON_SET_SIGNALS:
    values[sig] = 0
  if cancel:
    values["ACC_Cancel"] = 1
  if inject:
    if inject.get("accel"):
      values["ACC_Accel"] = 1
    if inject.get("decel"):
      values["ACC_Decel"] = 1
    if inject.get("resume"):
      values["ACC_Resume"] = 1
    if inject.get("dist_inc"):
      values["ACC_Distance_Inc"] = 1
  return packer.make_can_msg(cruise_msg, bus, values)


def chrysler_checksum(address: int, sig, d: bytearray) -> int:
  # standard CRC-8 SAE J1850 (poly 0x1D, init 0xFF, final XOR 0xFF)
  crc = 0xFF
  for i in range(len(d) - 1):
    crc ^= d[i]
    crc = CRC8J1850[crc]
  return crc ^ 0xFF


def fca_giorgio_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0
  for i in range(len(d) - 1):
    crc ^= d[i]
    crc = CRC8J1850[crc]
  if address == 0xDE:
    return crc ^ 0x10
  elif address == 0x106:
    return crc ^ 0xF6
  elif address == 0x122:
    return crc ^ 0xF1
  else:
    return crc ^ 0x0A
