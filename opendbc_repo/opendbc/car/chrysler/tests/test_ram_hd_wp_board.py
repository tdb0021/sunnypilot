import unittest

from opendbc.can.packer import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.values import CAR, DBC
from opendbc.car.chrysler.wp_board import (
  TRANS_GEAR_ADDR, WP_BOARD_ADDR, WP_PROTOCOL_ID, WP_STATE_IDLE, WP_STATE_RAMPING_DOWN,
  WP_STATE_RAMPING_UP, WP_STATE_READY,
  WP_STALE_NS, board_compatible, capture_trans_gear, capture_wp_board, engaged_forward_gear,
  in_forward_shifter, parse_wp_board,
)
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP

DT_NS = 10_000_000  # 100 Hz control loop
STEER_ADDR = 0x276
# First LKAS enable waits for the existing 200-frame falling-edge delay.
ENABLE_FRAMES = 260


def _fingerprint_wp_board():
  fingerprint = gen_empty_fingerprint()
  fingerprint[0][0x23A] = 8
  fingerprint[0][WP_BOARD_ADDR] = 4
  return fingerprint


def _wp_frame(state=WP_STATE_READY, speed_kph=65.0, protocol=WP_PROTOCOL_ID):
  raw = int(round(speed_kph * 128.0))
  return bytes([protocol, state, (raw >> 8) & 0xFF, raw & 0xFF])


def _gear_frame(byte1):
  return bytes([0x00, byte1, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00])


# Transmission_Status Gear_State: 0 park, 1 reverse, 2 neutral, 4 drive.
GEAR_PARK, GEAR_REVERSE, GEAR_NEUTRAL, GEAR_DRIVE = 0, 1, 2, 4


def _params(candidate, fingerprint):
  CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=True, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
  return CP, CP_SP


def _crc8_j1850(data: bytes) -> int:
  crc = 0xFF
  for b in data:
    crc ^= b
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ 0xFF


class TestRamHdWpBoardHelpers(unittest.TestCase):
  def test_capture_requires_bus0_and_parses_status(self):
    frame = _wp_frame(WP_STATE_READY, 40.0)
    packets = [(10, [(WP_BOARD_ADDR, frame, 0), (WP_BOARD_ADDR, b"\x00\x00\x00\x00", 2)])]
    dat, nanos = capture_wp_board(packets)
    self.assertEqual(dat, frame)
    self.assertEqual(nanos, 10)
    protocol, state, speed = parse_wp_board(dat)
    self.assertEqual((protocol, state), (WP_PROTOCOL_ID, WP_STATE_READY))
    self.assertAlmostEqual(speed, 40.0)

  def test_old_protocol_and_stale_are_incompatible(self):
    now = 1_000_000_000
    self.assertFalse(board_compatible(b"\x00\x00\x00\x00", now, now))
    self.assertFalse(board_compatible(_wp_frame(), now - WP_STALE_NS - 1, now))
    self.assertTrue(board_compatible(_wp_frame(), now - WP_STALE_NS, now))

  def test_engaged_forward_gear_uses_low_nibble(self):
    now = 1_000_000_000
    self.assertTrue(engaged_forward_gear(_gear_frame(0x11), now, now))
    self.assertTrue(engaged_forward_gear(_gear_frame(0x21), now, now))  # 1->2 shift
    self.assertTrue(engaged_forward_gear(_gear_frame(0x54), now, now))  # 5->4 shift
    self.assertTrue(engaged_forward_gear(_gear_frame(0x99), now, now))
    self.assertFalse(engaged_forward_gear(_gear_frame(0x10), now, now))  # shifting into first
    self.assertFalse(engaged_forward_gear(_gear_frame(0x00), now, now))
    self.assertFalse(engaged_forward_gear(_gear_frame(0xBB), now, now))
    self.assertFalse(engaged_forward_gear(_gear_frame(0xFF), now, now))
    self.assertFalse(engaged_forward_gear(None, 0, now))
    self.assertFalse(engaged_forward_gear(_gear_frame(0x11), now - WP_STALE_NS - 1, now))

  def test_forward_shifter_includes_drive_low_manual(self):
    GS = structs.CarState.GearShifter
    self.assertTrue(in_forward_shifter(GS.drive, 4))
    self.assertTrue(in_forward_shifter(GS.low, 3))
    self.assertTrue(in_forward_shifter(GS.manumatic, 5))
    self.assertTrue(in_forward_shifter(GS.unknown, 5))  # unnamed low/manual Gear_State
    self.assertFalse(in_forward_shifter(GS.park, 0))
    self.assertFalse(in_forward_shifter(GS.reverse, 1))
    self.assertFalse(in_forward_shifter(GS.neutral, 2))
    self.assertFalse(in_forward_shifter(GS.unknown, None))

  def test_capture_trans_gear_bus0(self):
    frame = _gear_frame(0x11)
    packets = [(10, [(TRANS_GEAR_ADDR, frame, 0), (TRANS_GEAR_ADDR, _gear_frame(0x22), 2)])]
    dat, nanos = capture_trans_gear(packets)
    self.assertEqual(dat, frame)
    self.assertEqual(nanos, 10)


class TestRamHdWpBoardPacking(unittest.TestCase):
  def test_request_bit_packs_into_byte4_and_checksum(self):
    CP, _ = _params(CAR.RAM_HD_5TH_GEN, _fingerprint_wp_board())
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    _, idle, _ = chryslercan.create_lkas_command(packer, CP, 0, False, False)
    _, req, _ = chryslercan.create_lkas_command(packer, CP, 0, False, True)
    self.assertEqual(idle[4] & 0x01, 0)
    self.assertEqual(req[4] & 0x01, 1)
    self.assertEqual(req[4] & ~0x01, 0)
    self.assertEqual(req[5], 0)
    self.assertEqual(idle[7], _crc8_j1850(idle[:7]))
    self.assertEqual(req[7], _crc8_j1850(req[:7]))
    self.assertNotEqual(idle[7], req[7])

  def test_other_cars_have_no_request_signal(self):
    for candidate in (CAR.RAM_1500_5TH_GEN, CAR.CHRYSLER_PACIFICA_2018):
      CP, _ = _params(candidate, gen_empty_fingerprint())
      packer = CANPacker(DBC[candidate][Bus.pt])
      _, dat, _ = chryslercan.create_lkas_command(packer, CP, 0, False, True)
      if candidate == CAR.RAM_1500_5TH_GEN:
        self.assertEqual(dat[4], 0)


class TestRamHdWpBoardHandshake(unittest.TestCase):
  def _ci(self, fingerprint=None, v_ego=10.0):
    fingerprint = fingerprint if fingerprint is not None else _fingerprint_wp_board()
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, fingerprint)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CI.CS.out.vEgo = v_ego
    self._packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    self._gear_state = GEAR_DRIVE
    self._gear_byte1 = 0x11
    self._send_gear = True
    return CI, CP, CP_SP

  def _gear_packets(self, now):
    frames = []
    if self._send_gear:
      frames.append(self._packer.make_can_msg("Transmission_Status", 0, {"Gear_State": self._gear_state}))
      frames.append((TRANS_GEAR_ADDR, _gear_frame(self._gear_byte1), 0))
    return frames

  def _run(self, CI, CC, CC_SP, n, board=None, t0=1_000_000_000, stale=False):
    last = None
    now = t0
    for _ in range(n):
      frames = self._gear_packets(now)
      if board is not None and not stale:
        frames.append((WP_BOARD_ADDR, board, 0))
      CI.update([(now, frames)] if frames else [])
      CI.CS.out.vEgo = getattr(self, "_v_ego", CI.CS.out.vEgo)
      _, sends = CI.apply(CC.as_reader(), CC_SP, now)
      frames_out = [bytes(d) for a, d, b in sends if a == STEER_ADDR and b == 0]
      if frames_out:
        last = frames_out[-1]
      now += DT_NS
    return last, now

  def _engaged(self, enabled=True, lat=True, mads=False):
    CC = structs.CarControl()
    CC.enabled = enabled
    CC.latActive = lat
    CC.actuators.torque = 0.2
    CC_SP = structs.CarControlSP()
    CC_SP.mads.enabled = mads
    CC_SP.mads.available = mads
    return CC, CC_SP

  def test_fingerprint_sets_no_min_steering_speed(self):
    _, CP, CP_SP = self._ci()
    self.assertTrue(CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED)
    self.assertEqual(CP.minSteerSpeed, 0.0)

  def test_request_in_normal_mode(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged(enabled=True, lat=True, mads=False)
    frame, _ = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_READY, 65.0))
    self.assertEqual(frame[4] & 0x01, 1)
    self.assertEqual(frame[3] & 0x07, 2)

  def test_request_in_mads_mode(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged(enabled=False, lat=True, mads=True)
    frame, _ = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_READY, 65.0))
    self.assertEqual(frame[4] & 0x01, 1)
    self.assertEqual(frame[3] & 0x07, 2)

  def test_request_held_through_mads_paused_stop(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged(enabled=False, lat=True, mads=True)
    self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_READY, 65.0))
    # 30 s stop: cruise off, lateral paused, MADS still enabled.
    CC.latActive = False
    self._v_ego = 0.0
    frame, _ = self._run(CI, CC, CC_SP, 50, board=_wp_frame(WP_STATE_READY, 65.0), t0=4_000_000_000)
    self.assertEqual(frame[4] & 0x01, 1)
    self.assertEqual(frame[3] & 0x07, 0)

  def test_request_held_through_normal_stop(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged(enabled=True, lat=True, mads=False)
    self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_READY, 65.0))
    CC.latActive = False
    self._v_ego = 0.0
    frame, _ = self._run(CI, CC, CC_SP, 50, board=_wp_frame(WP_STATE_READY, 65.0), t0=4_000_000_000)
    self.assertEqual(frame[4] & 0x01, 1)

  def test_release_on_disengage(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged(enabled=True, lat=True, mads=False)
    self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_READY, 65.0))
    CC.enabled = CC.latActive = False
    CC_SP.mads.enabled = False
    frame, _ = self._run(CI, CC, CC_SP, 20, board=_wp_frame(WP_STATE_READY, 65.0), t0=4_000_000_000)
    self.assertEqual(frame[4] & 0x01, 0)
    self.assertEqual(frame[3] & 0x07, 0)

  def test_withholds_steering_until_ready(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged()
    frame, now = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_RAMPING_UP, 40.0))
    self.assertEqual(frame[4] & 0x01, 1)
    self.assertEqual(frame[3] & 0x07, 0)
    frame, _ = self._run(CI, CC, CC_SP, 10, board=_wp_frame(WP_STATE_READY, 65.0), t0=now)
    self.assertEqual(frame[3] & 0x07, 2)

  def test_immediate_steering_above_65_kph(self):
    CI, _, _ = self._ci(v_ego=20.0)  # 72 kph
    self._v_ego = 20.0
    CC, CC_SP = self._engaged()
    frame, _ = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_IDLE, 72.0))
    self.assertEqual(frame[4] & 0x01, 1)
    self.assertEqual(frame[3] & 0x07, 2)

  def test_stale_board_falls_back_to_stock_min_speed(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged()
    # Seed one compatible frame, then let it go stale.
    self._run(CI, CC, CC_SP, 4, board=_wp_frame(WP_STATE_READY, 65.0))
    frame, _ = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(), stale=True, t0=2_000_000_000)
    self.assertEqual(frame[4] & 0x01, 0)
    self.assertEqual(frame[3] & 0x07, 0)

    CI, _, _ = self._ci(v_ego=20.0)
    self._v_ego = 20.0
    frame, _ = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=None)
    self.assertEqual(frame[4] & 0x01, 0)
    self.assertEqual(frame[3] & 0x07, 2)

  def test_old_protocol_does_not_request_or_steer_low_speed(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged()
    frame, _ = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=b"\x00\x00\x00\x00")
    self.assertEqual(frame[4] & 0x01, 0)
    self.assertEqual(frame[3] & 0x07, 0)

  def test_ram_hd_without_board_unchanged(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x23A] = 8
    CI, CP, CP_SP = self._ci(fingerprint=fingerprint, v_ego=10.0)
    self.assertFalse(CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED)
    self.assertEqual(CP.minSteerSpeed, 16.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged()
    frame, _ = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame())
    self.assertEqual(frame[4] & 0x01, 0)
    self.assertEqual(frame[3] & 0x07, 0)

    CI, _, _ = self._ci(fingerprint=fingerprint, v_ego=20.0)
    self._v_ego = 20.0
    frame, _ = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=None)
    self.assertEqual(frame[4] & 0x01, 0)
    self.assertEqual(frame[3] & 0x07, 2)

  def test_other_cars_unaffected(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][WP_BOARD_ADDR] = 4
    for candidate, addr, active in (
      (CAR.RAM_1500_5TH_GEN, 0xA6, 2),
      (CAR.CHRYSLER_PACIFICA_2018, 0x292, 1),
    ):
      with self.subTest(candidate=candidate):
        CP, CP_SP = _params(candidate, fingerprint)
        CI = CarInterface(CP, CP_SP)
        CI.update([])
        CI.CS.out.vEgo = 20.0
        CC, CC_SP = self._engaged()
        last = None
        now = 1_000_000_000
        for _ in range(ENABLE_FRAMES):
          CI.update([(now, [(WP_BOARD_ADDR, _wp_frame(), 0)])])
          CI.CS.out.vEgo = 20.0
          _, sends = CI.apply(CC.as_reader(), CC_SP, now)
          frames = [bytes(d) for a, d, b in sends if a == addr]
          if frames:
            last = frames[-1]
          now += DT_NS
        self.assertIsNotNone(last)
        if candidate == CAR.RAM_1500_5TH_GEN:
          self.assertEqual(last[4] & 0x01, 0)
          self.assertEqual(last[3] & 0x07, active)
        else:
          # Pacifica LKAS_COMMAND is 6 bytes; control bit is bit 4 of byte 0.
          self.assertEqual(len(last), 6)
          self.assertEqual((last[0] >> 4) & 1, 1)

  def _steer_on(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged(enabled=False, lat=True, mads=True)
    frame, now = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_READY, 65.0))
    self.assertEqual(frame[4] & 0x01, 1)
    self.assertEqual(frame[3] & 0x07, 2)
    return CI, CC, CC_SP, now

  def test_reverse_neutral_park_drop_request(self):
    for gear_state, gear_byte1 in ((GEAR_REVERSE, 0xBB), (GEAR_NEUTRAL, 0x00), (GEAR_PARK, 0x00)):
      with self.subTest(gear_state=gear_state):
        CI, CC, CC_SP, now = self._steer_on()
        self._gear_state = gear_state
        self._gear_byte1 = gear_byte1
        frame, _ = self._run(CI, CC, CC_SP, 20, board=_wp_frame(WP_STATE_READY, 65.0), t0=now)
        self.assertEqual(frame[4] & 0x01, 0)
        self.assertEqual(frame[3] & 0x07, 0)

  def test_holds_lkas_off_during_shift_into_first(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged()
    self._gear_byte1 = 0x10
    frame, now = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_READY, 65.0))
    self.assertEqual(frame[4] & 0x01, 1)  # request resumes in drive
    self.assertEqual(frame[3] & 0x07, 0)
    self._gear_byte1 = 0x11
    frame, _ = self._run(CI, CC, CC_SP, 10, board=_wp_frame(WP_STATE_READY, 65.0), t0=now)
    self.assertEqual(frame[3] & 0x07, 2)

  def test_enables_after_first_engaged_and_ready(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged()
    self._gear_byte1 = 0x10
    frame, now = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_RAMPING_UP, 40.0))
    self.assertEqual(frame[3] & 0x07, 0)
    self._gear_byte1 = 0x11
    frame, now = self._run(CI, CC, CC_SP, 10, board=_wp_frame(WP_STATE_RAMPING_UP, 50.0), t0=now)
    self.assertEqual(frame[3] & 0x07, 0)  # engaged, board not ready
    frame, _ = self._run(CI, CC, CC_SP, 10, board=_wp_frame(WP_STATE_READY, 65.0), t0=now)
    self.assertEqual(frame[4] & 0x01, 1)
    self.assertEqual(frame[3] & 0x07, 2)

  def test_upshift_does_not_drop_request_or_steering(self):
    CI, CC, CC_SP, now = self._steer_on()
    self._gear_byte1 = 0x21  # target 2, engaged 1
    frame, now = self._run(CI, CC, CC_SP, 20, board=_wp_frame(WP_STATE_READY, 65.0), t0=now)
    self.assertEqual(frame[4] & 0x01, 1)
    self.assertEqual(frame[3] & 0x07, 2)
    self._gear_byte1 = 0x22
    frame, _ = self._run(CI, CC, CC_SP, 20, board=_wp_frame(WP_STATE_READY, 65.0), t0=now)
    self.assertEqual(frame[4] & 0x01, 1)
    self.assertEqual(frame[3] & 0x07, 2)

  def test_missing_0144_does_not_newly_enable(self):
    CI, _, _ = self._ci(v_ego=10.0)
    self._v_ego = 10.0
    CC, CC_SP = self._engaged()
    self._send_gear = True
    self._gear_state = GEAR_DRIVE
    # Drive is present, but 0x144 never arrives.
    last = None
    now = 1_000_000_000
    for _ in range(ENABLE_FRAMES):
      frames = [
        self._packer.make_can_msg("Transmission_Status", 0, {"Gear_State": GEAR_DRIVE}),
        (WP_BOARD_ADDR, _wp_frame(WP_STATE_READY, 65.0), 0),
      ]
      CI.update([(now, frames)])
      CI.CS.out.vEgo = 10.0
      _, sends = CI.apply(CC.as_reader(), CC_SP, now)
      out = [bytes(d) for a, d, b in sends if a == STEER_ADDR and b == 0]
      if out:
        last = out[-1]
      now += DT_NS
    self.assertEqual(last[4] & 0x01, 1)
    self.assertEqual(last[3] & 0x07, 0)

  def test_return_to_drive_waits_for_ready_after_reverse(self):
    CI, CC, CC_SP, now = self._steer_on()
    self._gear_state = GEAR_REVERSE
    self._gear_byte1 = 0xBB
    frame, now = self._run(CI, CC, CC_SP, 20, board=_wp_frame(WP_STATE_RAMPING_DOWN, 40.0), t0=now)
    self.assertEqual(frame[4] & 0x01, 0)
    self.assertEqual(frame[3] & 0x07, 0)
    # Back to drive, still shifting into first, board still ramping down/up.
    self._gear_state = GEAR_DRIVE
    self._gear_byte1 = 0x10
    frame, now = self._run(CI, CC, CC_SP, 20, board=_wp_frame(WP_STATE_RAMPING_DOWN, 20.0), t0=now)
    self.assertEqual(frame[4] & 0x01, 1)
    self.assertEqual(frame[3] & 0x07, 0)
    self._gear_byte1 = 0x11
    frame, now = self._run(CI, CC, CC_SP, 10, board=_wp_frame(WP_STATE_RAMPING_UP, 50.0), t0=now)
    self.assertEqual(frame[3] & 0x07, 0)
    # Re-enable also waits out the existing 200-frame delay after the reverse drop.
    frame, _ = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=_wp_frame(WP_STATE_READY, 65.0), t0=now)
    self.assertEqual(frame[3] & 0x07, 2)

  def test_without_board_reverse_does_not_change_stock_gate(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x23A] = 8
    CI, _, CP_SP = self._ci(fingerprint=fingerprint, v_ego=20.0)
    self.assertFalse(CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED)
    self._v_ego = 20.0
    CC, CC_SP = self._engaged()
    self._gear_state = GEAR_REVERSE
    self._gear_byte1 = 0xBB
    frame, _ = self._run(CI, CC, CC_SP, ENABLE_FRAMES, board=None)
    self.assertEqual(frame[4] & 0x01, 0)
    self.assertEqual(frame[3] & 0x07, 2)  # stock path still uses speed, not the WP gear gate


if __name__ == "__main__":
  unittest.main()
