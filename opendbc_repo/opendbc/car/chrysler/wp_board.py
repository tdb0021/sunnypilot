"""Ram HD WP Mod Board handshake helpers.

The board sits between CAN-C and the steering module (STOM). It raises the
ESP_8 speed the STOM sees so openpilot can steer below the stock cutoff.
Protocol is a fixed contract with the board firmware.
"""
from __future__ import annotations

from opendbc.car import structs
from opendbc.car.common.conversions import Conversions as CV

WP_BOARD_ADDR = 0x4FF
WP_BOARD_BUS = 0
WP_BOARD_LEN = 4
WP_PROTOCOL_ID = 0xA5
WP_STATE_IDLE = 0
WP_STATE_RAMPING_UP = 1
WP_STATE_READY = 2
WP_STATE_RAMPING_DOWN = 3
WP_STALE_NS = 500_000_000  # 0.5 s
WP_SPOOF_SPEED_KPH = 65.0
WP_SPOOF_SPEED_MS = WP_SPOOF_SPEED_KPH * CV.KPH_TO_MS
# ESP_8 Vehicle_Speed is 128 raw counts per kph.
ESP_SPEED_RAW_PER_KPH = 128.0
# Stock Ram HD minSteerSpeed and the RAM_CARS off-hysteresis. Used when the
# truck is flagged NO_MIN_STEERING_SPEED but the compatible board is missing.
STOCK_RAM_HD_MIN_STEER_SPEED = 16.0  # m/s, ~36 mph
STOCK_RAM_HD_MIN_STEER_HYST = 0.5  # m/s

# 0x144 is 8 bytes at ~50 Hz. Byte 1: high nibble target gear, low nibble engaged gear.
TRANS_GEAR_ADDR = 0x144
TRANS_GEAR_BUS = 0
TRANS_GEAR_LEN = 8
TRANS_GEAR_STALE_NS = 500_000_000  # 0.5 s
# Low nibble 1-10 is a forward gear actually engaged. 0 is neutral/park/shifting
# (0x10), 0xB is reverse, 0xF is the startup invalid value.
ENGAGED_FORWARD_GEARS = frozenset(range(1, 11))
# Transmission_Status Gear_State: 0 P, 1 R, 2 N, 4 D. Other values cover low/manual.
SHIFTER_PARK_REVERSE_NEUTRAL = frozenset((0, 1, 2))
FORWARD_SHIFTER = frozenset((
  structs.CarState.GearShifter.drive,
  structs.CarState.GearShifter.low,
  structs.CarState.GearShifter.manumatic,
  structs.CarState.GearShifter.sport,
  structs.CarState.GearShifter.eco,
))


def capture_wp_board(can_packets) -> tuple[bytes, int] | None:
  """Latest bus-0 0x4FF frame from this CI.update batch, if any."""
  found = None
  for nanos, frames in can_packets:
    for address, dat, src in frames:
      if address == WP_BOARD_ADDR and src == WP_BOARD_BUS and len(dat) >= WP_BOARD_LEN:
        found = (bytes(dat[:WP_BOARD_LEN]), int(nanos))
  return found


def capture_trans_gear(can_packets) -> tuple[bytes, int] | None:
  """Latest bus-0 0x144 frame from this CI.update batch, if any."""
  found = None
  for nanos, frames in can_packets:
    for address, dat, src in frames:
      if address == TRANS_GEAR_ADDR and src == TRANS_GEAR_BUS and len(dat) >= TRANS_GEAR_LEN:
        found = (bytes(dat[:TRANS_GEAR_LEN]), int(nanos))
  return found


def board_fresh(dat: bytes | None, nanos: int, now_nanos: int) -> bool:
  if dat is None or len(dat) < WP_BOARD_LEN or nanos <= 0:
    return False
  return 0 <= (now_nanos - nanos) <= WP_STALE_NS


def board_compatible(dat: bytes | None, nanos: int, now_nanos: int) -> bool:
  """Fresh 0x4FF whose protocol id is 0xA5. Old firmware sends 00 00 00 00."""
  return board_fresh(dat, nanos, now_nanos) and dat[0] == WP_PROTOCOL_ID


def parse_wp_board(dat: bytes) -> tuple[int, int, float]:
  """Return (protocol_id, state, forwarded_speed_kph)."""
  protocol = dat[0]
  state = dat[1]
  speed_raw = (dat[2] << 8) | dat[3]
  return protocol, state, speed_raw / ESP_SPEED_RAW_PER_KPH


def spoof_requested(cc, cc_sp) -> bool:
  """Keep the spoof requested through stops and MADS pauses."""
  return bool(cc.enabled or cc.latActive or cc_sp.mads.enabled)


def trans_gear_fresh(dat: bytes | None, nanos: int, now_nanos: int) -> bool:
  if dat is None or len(dat) < TRANS_GEAR_LEN or nanos <= 0:
    return False
  return 0 <= (now_nanos - nanos) <= TRANS_GEAR_STALE_NS


def engaged_forward_gear(dat: bytes | None, nanos: int, now_nanos: int) -> bool:
  """True when a fresh 0x144 reports a forward gear actually engaged.

  Mixed nibbles such as 0x21 or 0x54 still count: the low nibble is the engaged
  gear. 0x10 (shifting into first) does not. Missing, stale, or 0xFF frames do not.
  """
  if not trans_gear_fresh(dat, nanos, now_nanos):
    return False
  return (dat[1] & 0x0F) in ENGAGED_FORWARD_GEARS


def in_forward_shifter(gear_shifter, gear_state: int | None) -> bool:
  """Drive, low, and manual/sport/eco count as in drive. Park, reverse, neutral do not."""
  if gear_shifter in FORWARD_SHIFTER:
    return True
  if gear_state is None:
    return False
  return int(gear_state) not in SHIFTER_PARK_REVERSE_NEUTRAL


def speeds_at_or_above_spoof(v_ego_ms: float, forwarded_kph: float) -> bool:
  real_kph = v_ego_ms * CV.MS_TO_KPH
  return real_kph >= WP_SPOOF_SPEED_KPH or forwarded_kph >= WP_SPOOF_SPEED_KPH


def board_allows_steer(state: int, forwarded_kph: float, v_ego_ms: float) -> bool:
  return state == WP_STATE_READY or speeds_at_or_above_spoof(v_ego_ms, forwarded_kph)


def fallback_lkas_control_bit(v_ego_ms: float, prev: bool) -> bool:
  """Stock Ram HD speed gate: on above 16 m/s, off below 15.5 m/s."""
  if v_ego_ms > STOCK_RAM_HD_MIN_STEER_SPEED:
    return True
  if v_ego_ms < (STOCK_RAM_HD_MIN_STEER_SPEED - STOCK_RAM_HD_MIN_STEER_HYST):
    return False
  return prev
