import unittest

from opendbc.can.packer import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.values import CAR, DBC
from opendbc.car.chrysler.wp_board import (
  WP_BOARD_ADDR, WP_PROTOCOL_ID, WP_STATE_IDLE, WP_STATE_RAMPING_UP, WP_STATE_READY,
  WP_STALE_NS, board_compatible, capture_wp_board, parse_wp_board,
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
    return CI, CP, CP_SP

  def _run(self, CI, CC, CC_SP, n, board=None, t0=1_000_000_000, stale=False):
    last = None
    now = t0
    for _ in range(n):
      packets = []
      if board is not None and not stale:
        packets = [(now, [(WP_BOARD_ADDR, board, 0)])]
      CI.update(packets)
      CI.CS.out.vEgo = getattr(self, "_v_ego", CI.CS.out.vEgo)
      _, sends = CI.apply(CC.as_reader(), CC_SP, now)
      frames = [bytes(d) for a, d, b in sends if a == STEER_ADDR and b == 0]
      if frames:
        last = frames[-1]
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


if __name__ == "__main__":
  unittest.main()
