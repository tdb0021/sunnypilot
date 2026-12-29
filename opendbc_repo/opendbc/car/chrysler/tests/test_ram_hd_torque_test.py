import os
import tempfile
import unittest

from opendbc.can.packer import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.ram_hd_torque_test import (
  BASE_LIMIT, CEILING, MAX_SPEED_MS, RamHdTorqueTest, RamHdTorqueTestUi, clamp_limit, map_normal_torque,
)
from opendbc.car.chrysler.values import CAR, DBC
from opendbc.car.chrysler.wp_board import TRANS_GEAR_ADDR, WP_BOARD_ADDR, WP_PROTOCOL_ID, WP_STATE_READY

DT_NS = 10_000_000
STEER_ADDR = 0x276
ENABLE_FRAMES = 260


def _fingerprint_wp_board():
  fingerprint = gen_empty_fingerprint()
  fingerprint[0][0x23A] = 8
  fingerprint[0][WP_BOARD_ADDR] = 4
  return fingerprint


def _wp_frame(state=WP_STATE_READY, speed_kph=65.0, protocol=WP_PROTOCOL_ID):
  raw = int(round(speed_kph * 128.0))
  return bytes([protocol, state, (raw >> 8) & 0xFF, raw & 0xFF])


def _gear_frame(byte1=0x11):
  return bytes([0x00, byte1, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00])


def _steer_torque(dat: bytes) -> int:
  raw = ((dat[1] << 8) | dat[2]) & 0x7FF
  return raw - 1024


class TestRamHdTorqueLimit(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.cmd = os.path.join(self.tmp.name, "cmd.json")
    self.status = os.path.join(self.tmp.name, "status.json")
    self.card = RamHdTorqueTest(self.cmd, self.status)
    self.ui = RamHdTorqueTestUi(self.cmd, self.status)

  def tearDown(self):
    self.tmp.cleanup()

  def test_starts_at_361(self):
    self.assertEqual(self.card.limit, BASE_LIMIT)
    self.assertEqual(BASE_LIMIT, 361)
    self.assertEqual(CEILING, 450)

  def test_step_up_and_down(self):
    self.assertEqual(self.card.step_up(), 362)
    self.assertEqual(self.card.step_up(), 363)
    self.assertEqual(self.card.step_down(), 362)
    self.assertEqual(self.card.step_down(), 361)
    self.assertEqual(self.card.step_down(), 361)

  def test_ceiling_450(self):
    self.card.limit = 449
    self.assertEqual(self.card.step_up(), 450)
    self.assertEqual(self.card.step_up(), 450)
    self.assertEqual(clamp_limit(999), 450)

  def test_reset_returns_to_361(self):
    self.card.step_up()
    self.card.step_up()
    self.card.note_fault()
    self.card.reset()
    self.assertEqual(self.card.limit, 361)
    self.assertIsNone(self.card.fault_limit)
    self.assertEqual(self.card.hold, 0)

  def test_normal_mapping_stays_on_361(self):
    self.assertEqual(map_normal_torque(1.0), 361)
    self.assertEqual(map_normal_torque(0.5), 180)
    self.assertEqual(map_normal_torque(-1.0), -361)
    self.card.limit = 400
    # Raising the ceiling does not change the mapped command.
    self.assertEqual(map_normal_torque(1.0), 361)
    target = self.card.steer_target(map_normal_torque(1.0), True, 5.0, False, 0)
    self.assertEqual(target, 361)

  def test_hold_commands_current_limit(self):
    self.card.limit = 370
    self.card.hold = 1
    self.assertEqual(self.card.steer_target(50, True, 5.0, False, 0), 370)
    self.card.hold = -1
    self.assertEqual(self.card.steer_target(50, True, 5.0, False, 0), -370)

  def test_hold_requires_lateral_and_low_speed(self):
    self.card.limit = 370
    self.card.hold = 1
    self.assertEqual(self.card.steer_target(40, False, 5.0, False, 0), 40)
    self.assertEqual(self.card.steer_target(40, True, MAX_SPEED_MS, False, 0), 40)
    self.assertEqual(self.card.steer_target(40, True, MAX_SPEED_MS - 0.01, False, 0), 370)

  def test_release_ramps_target_to_zero_before_lane_keep(self):
    self.card.hold = 1
    self.card.steer_target(20, True, 4.0, False, 0)
    self.card.hold = 0
    self.assertEqual(self.card.steer_target(20, True, 4.0, False, 80), 0)
    self.assertEqual(self.card.steer_target(20, True, 4.0, False, 0), 20)

  def test_fault_drops_command_and_records_limit(self):
    self.card.limit = 375
    self.card.hold = 1
    self.assertEqual(self.card.steer_target(370, True, 4.0, True, 370), 0)
    self.assertEqual(self.card.fault_limit, 375)
    self.assertEqual(self.card.hold, 0)
    # Further +1 presses do nothing after a fault.
    self.assertEqual(self.card.step_up(), 375)
    status = self.ui.read_status()
    self.card.write_status(0, True, 4.0)
    status = self.ui.read_status()
    self.assertEqual(status["fault_limit"], 375)
    self.assertEqual(status["limit"], 375)

  def test_ui_steps_are_applied_by_card(self):
    self.ui.press_up()
    self.ui.press_up()
    self.ui.press_down()
    self.card.poll_ui()
    self.assertEqual(self.card.limit, 362)
    self.ui.set_hold(-1)
    self.card.poll_ui()
    self.assertEqual(self.card.hold, -1)


class TestRamHdTorqueCarController(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    os.environ["RAM_HD_TORQUE_TEST_CMD"] = os.path.join(self.tmp.name, "cmd.json")
    os.environ["RAM_HD_TORQUE_TEST_STATUS"] = os.path.join(self.tmp.name, "status.json")
    fingerprint = _fingerprint_wp_board()
    CP = CarInterface.get_params(CAR.RAM_HD_5TH_GEN, fingerprint, [], alpha_long=True, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.RAM_HD_5TH_GEN, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
    self.CI = CarInterface(CP, CP_SP)
    self.CI.update([])
    self.packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    self.ui = RamHdTorqueTestUi()

  def tearDown(self):
    os.environ.pop("RAM_HD_TORQUE_TEST_CMD", None)
    os.environ.pop("RAM_HD_TORQUE_TEST_STATUS", None)
    self.tmp.cleanup()

  def _engaged(self, torque=0.2):
    CC = structs.CarControl()
    CC.enabled = True
    CC.latActive = True
    CC.actuators.torque = torque
    CC_SP = structs.CarControlSP()
    return CC, CC_SP

  def _run(self, CC, CC_SP, n, v_ego=5.0, fault=False, t0=1_000_000_000):
    last = None
    now = t0
    for _ in range(n):
      frames = [
        self.packer.make_can_msg("Transmission_Status", 0, {"Gear_State": 4}),
        (TRANS_GEAR_ADDR, _gear_frame(), 0),
        (WP_BOARD_ADDR, _wp_frame(), 0),
      ]
      self.CI.update([(now, frames)])
      self.CI.CS.out.vEgo = v_ego
      self.CI.CS.out.steerFaultTemporary = fault
      self.CI.CS.out.steeringTorqueEps = self.CI.CC.apply_torque_last
      _, sends = self.CI.apply(CC.as_reader(), CC_SP, now)
      frames_out = [bytes(d) for a, d, b in sends if a == STEER_ADDR and b == 0]
      if frames_out:
        last = frames_out[-1]
      now += DT_NS
    return last, now

  def test_reset_on_controller_start(self):
    self.assertEqual(self.CI.CC.ram_hd_torque_test.limit, 361)

  def test_full_scale_still_maps_to_361_after_raising_limit(self):
    CC, CC_SP = self._engaged(torque=1.0)
    self._run(CC, CC_SP, ENABLE_FRAMES)
    for _ in range(8):
      self.ui.press_up()
    last, _ = self._run(CC, CC_SP, 80, t0=4_000_000_000)
    self.assertEqual(self.CI.CC.ram_hd_torque_test.limit, 369)
    self.assertEqual(_steer_torque(last), 361)

  def test_hold_ramps_to_raised_limit_when_engaged(self):
    CC, CC_SP = self._engaged(torque=0.0)
    self._run(CC, CC_SP, ENABLE_FRAMES)
    for _ in range(5):
      self.ui.press_up()
    self.ui.set_hold(1)
    last, now = self._run(CC, CC_SP, 80, t0=4_000_000_000)
    self.assertEqual(self.CI.CC.ram_hd_torque_test.limit, 366)
    self.assertEqual(_steer_torque(last), 366)
    self.ui.set_hold(0)
    last, _ = self._run(CC, CC_SP, 80, t0=now)
    self.assertEqual(_steer_torque(last), 0)

  def test_hold_blocked_when_not_engaged_or_too_fast(self):
    CC, CC_SP = self._engaged(torque=0.0)
    self._run(CC, CC_SP, ENABLE_FRAMES)
    self.ui.press_up()
    self.ui.set_hold(1)
    CC.latActive = False
    last, now = self._run(CC, CC_SP, 40, t0=4_000_000_000)
    self.assertEqual(_steer_torque(last), 0)

    CC.latActive = True
    last, now = self._run(CC, CC_SP, ENABLE_FRAMES, t0=now)
    last, _ = self._run(CC, CC_SP, 80, v_ego=12.0, t0=now)
    self.assertEqual(_steer_torque(last), 0)

  def test_fault_ramps_to_zero_and_records_limit(self):
    CC, CC_SP = self._engaged(torque=0.0)
    self._run(CC, CC_SP, ENABLE_FRAMES)
    for _ in range(3):
      self.ui.press_up()
    self.ui.set_hold(1)
    last, now = self._run(CC, CC_SP, 80, t0=4_000_000_000)
    self.assertEqual(_steer_torque(last), 364)
    last, _ = self._run(CC, CC_SP, 80, fault=True, t0=now)
    self.assertEqual(_steer_torque(last), 0)
    self.assertEqual(self.CI.CC.ram_hd_torque_test.fault_limit, 364)
    status = self.ui.read_status()
    self.assertEqual(status["fault_limit"], 364)


if __name__ == "__main__":
  unittest.main()
