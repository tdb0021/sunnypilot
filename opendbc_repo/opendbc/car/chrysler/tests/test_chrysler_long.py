import unittest

import numpy as np

from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.chrysler import chryslercan
from opendbc.car.chrysler.carcontroller import torque_base, torque_gain
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.values import CAR, DBC, CarControllerParams, ChryslerSafetyFlags
from opendbc.sunnypilot.car.chrysler.mads import MadsDataSP

LongCtrlState = structs.CarControl.Actuators.LongControlState


def _params(candidate, alpha_long):
  fingerprint = gen_empty_fingerprint()
  CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=alpha_long, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=alpha_long, is_release_sp=False, docs=False)
  return CP, CP_SP


class TestChryslerLongitudinal(unittest.TestCase):
  def test_off_by_default(self):
    for candidate in (CAR.RAM_1500_5TH_GEN, CAR.RAM_HD_5TH_GEN):
      with self.subTest(candidate=candidate):
        CP, _ = _params(candidate, alpha_long=False)
        self.assertTrue(CP.alphaLongitudinalAvailable)
        self.assertFalse(CP.openpilotLongitudinalControl)
        self.assertTrue(CP.pcmCruise)
        self.assertFalse(CP.safetyConfigs[0].safetyParam & ChryslerSafetyFlags.LONG)

  def test_long_tuning_only_when_openpilot_long(self):
    p = CarControllerParams
    pid_accel_max = (p.MAX_TORQUE_CMD - p.TORQUE_OFFSET) / p.TORQUE_FROM_ACCEL
    for candidate in (CAR.RAM_1500_5TH_GEN, CAR.RAM_HD_5TH_GEN):
      with self.subTest(candidate=candidate, alpha_long=False):
        CP, CP_SP = _params(candidate, alpha_long=False)
        self.assertEqual(list(CP.longitudinalTuning.kiV), [0.])
        self.assertEqual(CarInterface.get_pid_accel_limits(CP, CP_SP, 20., 25.), (p.ACCEL_MIN, p.ACCEL_MAX))
      with self.subTest(candidate=candidate, alpha_long=True):
        CP, CP_SP = _params(candidate, alpha_long=True)
        self.assertEqual(list(CP.longitudinalTuning.kiBP), [0.])
        self.assertEqual(len(CP.longitudinalTuning.kiV), 1)
        self.assertAlmostEqual(CP.longitudinalTuning.kiV[0], 0.3)
        accel_min, accel_max = CarInterface.get_pid_accel_limits(CP, CP_SP, 20., 25.)
        self.assertEqual(accel_min, p.ACCEL_MIN)
        self.assertAlmostEqual(accel_max, pid_accel_max)
        self.assertLess(accel_max, p.ACCEL_MAX)

    for candidate in (CAR.CHRYSLER_PACIFICA_2018, CAR.JEEP_GRAND_CHEROKEE):
      with self.subTest(candidate=candidate):
        CP, _ = _params(candidate, alpha_long=True)
        self.assertEqual(list(CP.longitudinalTuning.kiV), [0.])

  def test_launch_accel_cap(self):
    p = CarControllerParams
    line_cap = (p.MAX_TORQUE_CMD - p.TORQUE_OFFSET) / p.TORQUE_FROM_ACCEL
    for candidate in (CAR.RAM_1500_5TH_GEN, CAR.RAM_HD_5TH_GEN):
      CP, CP_SP = _params(candidate, alpha_long=True)
      self.assertEqual(p.LAUNCH_ACCEL_MAX, [0.85, 0.85, 0.945])
      caps = {v: CarInterface.get_pid_accel_limits(CP, CP_SP, v, 25.)[1] for v in (0., 3., 6., 10., 13.4, 20.)}
      self.assertAlmostEqual(caps[0.], 0.85)
      self.assertAlmostEqual(caps[3.], 0.85)
      self.assertAlmostEqual(caps[6.], 0.85)
      self.assertAlmostEqual(caps[10.], float(np.interp(10., p.LAUNCH_ACCEL_BP, p.LAUNCH_ACCEL_MAX)))
      self.assertLess(caps[10.], line_cap)
      # At and above 13.4 m/s the line cap is unchanged.
      for v in (13.4, 20.):
        self.assertAlmostEqual(caps[v], line_cap)
      # Below 13.4 the table is used directly, including values under the line cap.
      for v in np.linspace(0., 13.3, 28):
        cap = CarInterface.get_pid_accel_limits(CP, CP_SP, float(v), 25.)[1]
        self.assertAlmostEqual(cap, float(np.interp(float(v), p.LAUNCH_ACCEL_BP, p.LAUNCH_ACCEL_MAX)))
        self.assertLessEqual(cap, line_cap + 1e-9)
        self.assertLess(torque_base(float(v)) + torque_gain(float(v)) * cap, 0.55 * p.MAX_TORQUE_CMD)
      # off without openpilot long
      CP, CP_SP = _params(candidate, alpha_long=False)
      self.assertEqual(CarInterface.get_pid_accel_limits(CP, CP_SP, 3., 25.), (p.ACCEL_MIN, p.ACCEL_MAX))

  def test_toggle_enables_ram_only(self):
    for candidate in (CAR.RAM_1500_5TH_GEN, CAR.RAM_HD_5TH_GEN):
      with self.subTest(candidate=candidate):
        CP, _ = _params(candidate, alpha_long=True)
        self.assertTrue(CP.openpilotLongitudinalControl)
        self.assertFalse(CP.pcmCruise)
        self.assertEqual(CP.longitudinalActuatorDelay, 0.5)
        self.assertTrue(CP.safetyConfigs[0].safetyParam & ChryslerSafetyFlags.LONG)
        self.assertEqual(CP.minEnableSpeed, -1.0)

    for candidate in (CAR.CHRYSLER_PACIFICA_2018, CAR.JEEP_GRAND_CHEROKEE):
      with self.subTest(candidate=candidate):
        CP, _ = _params(candidate, alpha_long=True)
        self.assertFalse(CP.alphaLongitudinalAvailable)
        self.assertFalse(CP.openpilotLongitudinalControl)
        self.assertFalse(CP.safetyConfigs[0].safetyParam & ChryslerSafetyFlags.LONG)

  def test_op_long_ignores_stock_acc_active(self):
    # Stock ACC on the camera bus can show ACC_ACTIVE because buttons are still
    # forwarded. openpilot longitudinal must not report that as cruise enabled.
    for candidate in (CAR.RAM_1500_5TH_GEN, CAR.RAM_HD_5TH_GEN):
      packer = CANPacker(DBC[candidate][Bus.pt])
      frames = []
      for counter in (0, 1):
        frames.append(packer.make_can_msg("DAS_3", 2, {
          "ACC_ACTIVE": 1,
          "ACC_AVAILABLE": 1,
          "COUNTER": counter,
        }))
      for alpha_long in (False, True):
        with self.subTest(candidate=candidate, alpha_long=alpha_long):
          CP, CP_SP = _params(candidate, alpha_long=alpha_long)
          CI = CarInterface(CP, CP_SP)
          CI.update([])
          CS, _ = CI.update([(0, frames)])
          self.assertTrue(CS.cruiseState.available)
          self.assertEqual(CS.cruiseState.enabled, not alpha_long)
          self.assertTrue(CI.CS.stock_acc_active)

  def _cruise_step(self, CI, packer, state):
    state["ctr"] = (state["ctr"] + 1) & 0xF
    das = packer.make_can_msg("DAS_3", 2, {
      "ACC_AVAILABLE": int(state["available"]),
      "ACC_ACTIVE": int(state["active"]),
      "COUNTER": state["ctr"],
    })
    esp = packer.make_can_msg("ESP_1", 0, {
      "ACC_Enabled": int(state["enabled"]),
      "COUNTER": state["ctr"],
    })
    CS, _ = CI.update([(0, [das, esp])])
    return CS

  def test_available_is_raw_stock_main(self):
    # available follows the stock DAS_3 ACC_AVAILABLE on the frame it changes, with or
    # without openpilot long. No hold, and ESP_1 ACC_Enabled (an echo of our own DAS_3)
    # must not keep it up. The panda exits MADS lateral on the same edge.
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=alpha_long)
        CI = CarInterface(CP, CP_SP)
        CI.update([])
        state = {"ctr": 0, "available": 1, "active": 0, "enabled": 1}
        CS = self._cruise_step(CI, packer, state)
        self.assertTrue(CS.cruiseState.available)
        self.assertTrue(CI.CS.stock_acc_available)
        state["available"] = 0
        for _ in range(60):
          CS = self._cruise_step(CI, packer, state)
          self.assertFalse(CS.cruiseState.available)
          self.assertFalse(CI.CS.stock_acc_available)
        state["available"] = 1
        CS = self._cruise_step(CI, packer, state)
        self.assertTrue(CS.cruiseState.available)

    # Stock ACC active only reports enabled when openpilot long is off.
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=False)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    state = {"ctr": 0, "available": 1, "active": 1, "enabled": 1}
    CS = self._cruise_step(CI, packer, state)
    self.assertTrue(CS.cruiseState.enabled)
    state["available"] = 0
    CS = self._cruise_step(CI, packer, state)
    self.assertFalse(CS.cruiseState.available)
    self.assertTrue(CS.cruiseState.enabled)

  def test_stock_acc_cancel_rate_limit(self):
    # Ram 1500 long keeps the standalone stock-ACC cancel (the panda still forwards its buttons).
    # Ram HD long sends it in the mirrored button frame instead, see TestChryslerCruiseButtonMirror.
    CP, CP_SP = _params(CAR.RAM_1500_5TH_GEN, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    self.assertEqual(CI.CS.cruise_btns, "CRUISE_BUTTONS")
    CI.CS.stock_acc_active = True
    CC = structs.CarControl()
    sent_at = []
    for i in range(20):
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      buttons = [msg for msg in sends if msg[0] == 0xB1]
      if not buttons:
        continue
      self.assertEqual(len(buttons), 1)
      addr, dat, bus = buttons[0]
      self.assertEqual(bus, 2)
      self.assertEqual(dat[0] & 0x1, 1)
      sent_at.append(i)
    # Shared with the existing button path: (frame - last) * 0.01 > 0.05, so every 6 frames.
    self.assertEqual(sent_at, [6, 12, 18])

    CI.CS.stock_acc_active = False
    for _ in range(20):
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      self.assertFalse(any(msg[0] == 0xB1 for msg in sends))

  def test_ram_hd_safety_flag_includes_platform(self):
    CP, _ = _params(CAR.RAM_HD_5TH_GEN, alpha_long=True)
    self.assertTrue(CP.safetyConfigs[0].safetyParam & ChryslerSafetyFlags.RAM_HD)
    self.assertTrue(CP.safetyConfigs[0].safetyParam & ChryslerSafetyFlags.LONG)

  def _das3(self, CI, CC):
    # The first frame's counter does not match the parser's expected counter, so keep two.
    das3 = []
    for _ in range(4):
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      das3.extend(msg for msg in sends if msg[0] == 0x1F4)
      if len(das3) >= 2:
        break
    self.assertGreaterEqual(len(das3), 2)
    parser = CANParser("chrysler_ram_hd_generated", [("DAS_3", 50)], 0)
    parser.update([(0, das3[-2:])])
    return parser.vl["DAS_3"]

  def _torques(self, CI, CC, n_apply):
    """Run n_apply controller frames and return the DAS_3 ENGINE_TORQUE_REQUEST (Nm) of each frame sent."""
    out = []
    for _ in range(n_apply):
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      for addr, dat, _bus in sends:
        if addr == 0x1F4:
          raw = ((dat[0] & 0x1F) << 8) | dat[1]  # 13 bits, MSB at bit 4 of byte 0
          out.append(raw * 0.25 - 500.0)
    return out

  def _settled_das3(self, CI, CC):
    # The torque request ramps up at TORQUE_RISE_RATE, so let it get there first.
    self._torques(CI, CC, 260)
    return self._das3(CI, CC)

  def _long_ci(self, vego=25.0):
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CI.CS.out.vEgo = vego
    CC = structs.CarControl()
    CC.enabled = True
    CC.longActive = True
    CC.actuators.longControlState = LongCtrlState.pid
    return CI, CC

  def test_speed_dependent_torque_map_values(self):
    p = CarControllerParams
    self.assertEqual(p.TORQUE_MAP_BP, [0., 5., 10., 15., 20., 25., 30., 35.])
    self.assertEqual(p.TORQUE_BASE, [10., 15., 30., 55., 95., 200., 255., 290.])
    self.assertEqual(p.TORQUE_GAIN, [130., 200., 265., 360., 470., 540., 670., 670.])
    # Exact at the breakpoints.
    for bp, base, gain in zip(p.TORQUE_MAP_BP, p.TORQUE_BASE, p.TORQUE_GAIN, strict=True):
      self.assertEqual(torque_base(bp), base)
      self.assertEqual(torque_gain(bp), gain)
    # Linear in between, clamped outside the table.
    self.assertAlmostEqual(torque_base(12.5), 42.5)
    self.assertAlmostEqual(torque_gain(12.5), 312.5)
    self.assertAlmostEqual(torque_base(27.5), 227.5)
    self.assertEqual(torque_base(-1.0), 10.0)
    self.assertEqual(torque_base(50.0), 290.0)
    self.assertEqual(torque_gain(50.0), 670.0)
    # Both tables only ever increase with speed.
    self.assertTrue(all(b >= a for a, b in zip(p.TORQUE_BASE, p.TORQUE_BASE[1:], strict=False)))
    self.assertTrue(all(b >= a for a, b in zip(p.TORQUE_GAIN, p.TORQUE_GAIN[1:], strict=False)))

  def test_controller_torque_follows_speed_map_and_cap(self):
    p = CarControllerParams
    for vego in (1.5, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 12.5):
      with self.subTest(vego=vego):
        for accel in (0.0, 0.3, 0.6, 1.0, 5.0):
          CI, CC = self._long_ci(vego)
          CC.actuators.accel = accel
          want = min(float(np.interp(vego, p.TORQUE_MAP_BP, p.TORQUE_BASE)) +
                     float(np.interp(vego, p.TORQUE_MAP_BP, p.TORQUE_GAIN)) * min(accel, p.ACCEL_MAX), p.MAX_TORQUE_CMD)
          got = self._torques(CI, CC, 400)[-1]
          self.assertLessEqual(got, p.MAX_TORQUE_CMD)
          self.assertAlmostEqual(got, want, delta=0.25, msg=(vego, accel))
    # Same request, much less torque at low speed than at highway speed (old map: 365 Nm for both).
    lo, _ = self._long_ci(5.0)
    hi, _ = self._long_ci(30.0)
    _, CC = self._long_ci()
    CC.actuators.accel = 0.3
    self.assertLess(self._torques(lo, CC, 400)[-1], 100.0)
    self.assertGreater(self._torques(hi, CC, 400)[-1], 400.0)

  def test_rise_limit_is_5_nm_per_frame_at_every_speed(self):
    for vego in (2.0, 10.0, 25.0, 33.0):
      with self.subTest(vego=vego):
        CI, CC = self._long_ci(vego)
        CC.actuators.accel = 0.0
        self._torques(CI, CC, 40)
        CC.actuators.accel = 1.5
        seq = self._torques(CI, CC, 400)
        steps = [b - a for a, b in zip(seq, seq[1:], strict=False)]
        self.assertLessEqual(max(steps), 5.0 + 1e-9)
        self.assertTrue(any(abs(st - 5.0) < 1e-9 for st in steps))

  def test_torque_rise_step_is_250_nm_per_second(self):
    p = CarControllerParams
    self.assertEqual(p.TORQUE_RISE_RATE, 250.0)
    CI, CC = self._long_ci()
    CC.actuators.accel = 0.2  # 200 + 540 * 0.2 = 308 Nm at 25 m/s
    self._torques(CI, CC, 120)
    self.assertEqual(self._torques(CI, CC, 2), [308.0])
    # DAS_3 is 50 Hz, so 250 Nm/s is 5 Nm (20 raw counts) per frame.
    CC.actuators.accel = 5.0  # clipped to MAX_TORQUE_CMD
    seq = self._torques(CI, CC, 200)
    steps = [b - a for a, b in zip([308.0] + seq, seq, strict=False)]
    self.assertEqual(len(seq), 100)
    self.assertTrue(all(abs(st - 5.0) < 1e-9 for st in steps[:82]), steps[:5])
    self.assertEqual(seq[0], 313.0)
    self.assertEqual(seq[-1], p.MAX_TORQUE_CMD)
    self.assertLess(max(seq), p.MAX_TORQUE)
    # 308 -> 720 Nm takes 83 frames (82 full steps, then 2 Nm), 1.66 s.
    self.assertEqual(sum(1 for t in seq if t < p.MAX_TORQUE_CMD), 82)
    self.assertTrue(all(0 <= b - a <= 5.0 + 1e-9 for a, b in zip(seq, seq[1:], strict=False)))

  def test_torque_decrease_is_not_limited(self):
    CI, CC = self._long_ci()
    CC.actuators.accel = 5.0
    self._torques(CI, CC, 260)
    self.assertEqual(self._torques(CI, CC, 2), [CarControllerParams.MAX_TORQUE_CMD])
    CC.actuators.accel = -0.1  # 200 - 54 = 146 Nm at 25 m/s, still above the friction-brake threshold
    self.assertEqual(self._torques(CI, CC, 2)[0], 146.0)
    CC.actuators.accel = 0.2
    self._torques(CI, CC, 40)
    CC.actuators.accel = 0.0
    self.assertEqual(self._torques(CI, CC, 2)[0], 200.0)

  def test_torque_ramp_starts_from_base_torque_after_brake_mode(self):
    p = CarControllerParams
    for vego, base in ((25.0, 200.0), (5.0, 15.0), (12.5, 42.5), (30.0, 255.0)):
      with self.subTest(vego=vego):
        CI, CC = self._long_ci(vego)
        CC.actuators.accel = -1.0
        seq = self._torques(CI, CC, 20)
        # Brake mode still sends BRAKE_TORQUE.
        self.assertTrue(all(t == p.BRAKE_TORQUE for t in seq))
        # Leaving brake mode with a big request: the ramp is seeded at base(vEgo), not at -80 Nm,
        # then rises 5 Nm per frame.
        CC.actuators.accel = 0.9
        seq = self._torques(CI, CC, 40)
        self.assertEqual(seq[0], base + 5.0)
        self.assertEqual(seq[1], base + 10.0)
        self.assertTrue(all(abs((b - a) - 5.0) < 1e-9 for a, b in zip(seq, seq[1:], strict=False)))
        # Dropping back into brake mode mid-ramp sends the brake torque, then re-seeds at base.
        CC.actuators.accel = -1.0
        self.assertEqual(self._torques(CI, CC, 2), [p.BRAKE_TORQUE])
        CC.actuators.accel = 0.9
        self.assertEqual(self._torques(CI, CC, 2), [base + 5.0])

  def test_post_brake_seed_follows_speed_while_braking(self):
    # The seed is refreshed every brake-mode frame, so it is base(vEgo) at the moment of exit.
    CI, CC = self._long_ci(5.0)
    CC.actuators.accel = -1.0
    self._torques(CI, CC, 10)
    CI.CS.out.vEgo = 30.0
    self._torques(CI, CC, 2)
    CC.actuators.accel = 0.9
    self.assertEqual(self._torques(CI, CC, 2), [255.0 + 5.0])

  def test_torque_ramp_resets_on_engage_disengage_and_gas_override(self):
    p = CarControllerParams
    CI, CC = self._long_ci()
    CC.actuators.accel = 0.9  # 695 Nm
    seq = self._torques(CI, CC, 12)
    # Fresh engage starts at base(vEgo) (200 Nm at 25 m/s), not 0 and not the full request.
    self.assertEqual(seq[:3], [200.0, 205.0, 210.0])
    self.assertIsNotNone(CI.CC.torque_last)

    # Disengage drops to 0 and clears the ramp. Re-engage starts again from the hold torque.
    CC.longActive = False
    seq = self._torques(CI, CC, 4)
    self.assertTrue(all(t == 0.0 for t in seq))
    self.assertIsNone(CI.CC.torque_last)
    CC.longActive = True
    self.assertEqual(self._torques(CI, CC, 2), [200.0])

    # Gas override parks at -90 Nm and clears the ramp; releasing the pedal does not resume the old
    # value and does not start from -90 Nm either.
    self._torques(CI, CC, 60)
    self.assertGreater(CI.CC.torque_last, 200.0 + 50)
    CI.CS.out.gasPressed = True
    seq = self._torques(CI, CC, 4)
    self.assertTrue(all(t == p.GAS_OVERRIDE_TORQUE for t in seq))
    self.assertIsNone(CI.CC.torque_last)
    CI.CS.out.gasPressed = False
    self.assertEqual(self._torques(CI, CC, 2), [200.0])

    # Brake pedal also clears it.
    self._torques(CI, CC, 20)
    CI.CS.out.brakePressed = True
    self._torques(CI, CC, 4)
    self.assertIsNone(CI.CC.torque_last)
    CI.CS.out.brakePressed = False

  def test_low_requests_are_not_delayed_by_the_ramp(self):
    # A request at or below the hold torque is sent as is, also on a fresh engage.
    CI, CC = self._long_ci()
    CC.actuators.accel = -0.1  # 146 Nm at 25 m/s
    self.assertEqual(self._torques(CI, CC, 2), [146.0])

  def _brake_frames(self, CI, CC, n_apply):
    """Run n_apply controller frames, return (DECEL_REQ, ACC_DECEL m/s^2, torque Nm) per DAS_3 frame sent."""
    out = []
    for _ in range(n_apply):
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      for addr, dat, _bus in sends:
        if addr == 0x1F4:
          raw_decel = ((dat[2] & 0x0F) << 8) | dat[3]
          raw_trq = ((dat[0] & 0x1F) << 8) | dat[1]
          out.append(((dat[4] >> 4) & 0x7, raw_decel * 0.004885 - 16.0, raw_trq * 0.25 - 500.0))
    return out

  def test_far_cruise_lead_does_not_drag_a_small_overspeed(self):
    # Route 5a: +0.4 mph over 55 with a far non-braking lead. Lead-present drag fired; the no-lead rule would not.
    p = CarControllerParams
    vego = 55.2 * 0.44704
    CI, CC = self._long_ci(vego)
    CC.hudControl.setSpeed = vego - 0.4 * 0.44704
    CC.hudControl.leadVisible = True
    CC.actuators.accel = -0.5  # raw torque is past the -35 Nm lead-drag entry, still above the friction brake
    held = structs.CarControlSP()
    seq = []
    for _ in range(8):
      _, sends = CI.apply(CC.as_reader(), held, 0)
      for addr, dat, _bus in sends:
        if addr == 0x1F4:
          raw_trq = ((dat[0] & 0x1F) << 8) | dat[1]
          seq.append(raw_trq * 0.25 - 500.0)
    self.assertTrue(seq)
    self.assertTrue(all(t == p.COAST_TORQUE_FLOOR for t in seq))
    # Same request with the far-lead gate open: the no-lead rule only drags above 3 mph over, so this stays at the -8 floor.
    CI, CC = self._long_ci(vego)
    CC.hudControl.setSpeed = vego - 0.4 * 0.44704
    CC.hudControl.leadVisible = True
    CC.actuators.accel = -0.5
    ignored = structs.CarControlSP(irrelevantLead=True)
    seq = []
    for _ in range(8):
      _, sends = CI.apply(CC.as_reader(), ignored, 0)
      for addr, dat, _bus in sends:
        if addr == 0x1F4:
          raw_trq = ((dat[0] & 0x1F) << 8) | dat[1]
          seq.append(raw_trq * 0.25 - 500.0)
    self.assertTrue(seq)
    self.assertTrue(all(abs(t - p.DRAG_WINDOW_FLOOR) < 0.3 for t in seq))
    self.assertFalse(CI.CC.drag)

  def test_no_lead_overspeed_decel_ramps_from_measured_and_bypasses(self):
    from opendbc.car import DT_CTRL
    p = CarControllerParams
    self.assertEqual(p.NO_LEAD_BRAKE_JERK, 0.4)
    self.assertEqual(p.NO_LEAD_BRAKE_BYPASS_ACCEL, -1.0)
    step = p.NO_LEAD_BRAKE_JERK * DT_CTRL
    vego = 30.0
    measured = -0.1
    request = -0.8

    def setup(accel, lead=False, stopping=False):
      CI, CC = self._long_ci(vego)
      CI.CS.out.aEgo = measured
      CC.hudControl.setSpeed = vego - (p.DRAG_ENTER_OVERSPEED + 0.5)
      CC.hudControl.leadVisible = lead
      CC.actuators.accel = accel
      if stopping:
        CC.actuators.longControlState = LongCtrlState.stopping
      return CI, CC

    CI, CC = setup(request)
    seq = self._brake_frames(CI, CC, 400)
    start = min(max(measured, p.COAST_BRAKE_ACCEL), 0.0)
    # DAS_3 is every other control frame, and each control frame moves one jerk step.
    expect = start
    for frame in seq:
      expect = float(np.clip(request, expect - step, expect + step))
      self.assertAlmostEqual(frame[1], expect, delta=0.003)
      expect = float(np.clip(request, expect - step, expect + step))
    self.assertAlmostEqual(seq[-1][1], request, delta=0.003)
    self.assertAlmostEqual(seq[0][1], start - step, delta=0.004)
    for a, b in zip(seq, seq[1:], strict=False):
      self.assertLessEqual(a[1] - b[1], 2 * step + 0.006)
      self.assertGreaterEqual(b[1], request - 0.004)

    # Mild lead entry now ramps. Stopping and a hard request still bypass.
    for lead, stopping, accel in ((False, True, request), (False, False, -1.0), (True, False, -1.2)):
      CI, CC = setup(accel, lead=lead, stopping=stopping)
      first = self._brake_frames(CI, CC, 2)[0][1]
      self.assertAlmostEqual(first, accel, places=2)
      self.assertIsNone(CI.CC.decel_ramp)

  def test_mild_lead_brake_ramps_and_hard_request_bypasses(self):
    from opendbc.car import DT_CTRL
    p = CarControllerParams
    self.assertEqual(p.LEAD_BRAKE_JERK, 1.5)
    self.assertEqual(p.LEAD_BRAKE_BYPASS_ACCEL, -1.2)
    vego = 28.0
    measured = -0.2
    request = -0.8
    CI, CC = self._long_ci(vego)
    CI.CS.out.aEgo = measured
    CC.hudControl.leadVisible = True
    CC.actuators.accel = request
    seq = self._brake_frames(CI, CC, 80)
    step = p.LEAD_BRAKE_JERK * DT_CTRL
    start = p.BRAKE_ENTER_ACCEL
    self.assertGreater(seq[0][1], request + 0.05)
    self.assertAlmostEqual(seq[0][1], start - step, delta=0.01)
    for a, b in zip(seq, seq[1:], strict=False):
      self.assertLessEqual(a[1] - b[1], 2 * step + 0.01)
    self.assertAlmostEqual(seq[-1][1], request, delta=0.02)

    CI, CC = self._long_ci(vego)
    CI.CS.out.aEgo = measured
    CC.hudControl.leadVisible = True
    CC.actuators.accel = -1.3
    first = self._brake_frames(CI, CC, 2)[0][1]
    self.assertAlmostEqual(first, -1.3, places=2)
    self.assertIsNone(CI.CC.decel_ramp)

    # Plan already at -1.0 bypasses the ramp even if the command is still mild.
    CI, CC = self._long_ci(vego)
    CI.CS.out.aEgo = measured
    CC.hudControl.leadVisible = True
    CC.actuators.accel = -0.8
    hard_plan = structs.CarControlSP(aTarget=-1.0)
    first = None
    for _ in range(2):
      _, sends = CI.apply(CC.as_reader(), hard_plan, 0)
      for addr, dat, _bus in sends:
        if addr == 0x1F4 and first is None:
          raw_decel = ((dat[2] & 0x0F) << 8) | dat[3]
          first = raw_decel * 0.004885 - 16.0
    self.assertAlmostEqual(first, -0.8, places=2)
    self.assertIsNone(CI.CC.decel_ramp)

    # FCW comes from CarControlSP. A mild lead command must not ramp while FCW is set.
    CI, CC = self._long_ci(vego)
    CI.CS.out.aEgo = measured
    CC.hudControl.leadVisible = True
    CC.actuators.accel = -0.8
    fcw_plan = structs.CarControlSP(aTarget=-0.8, fcw=True)
    first = None
    for _ in range(2):
      _, sends = CI.apply(CC.as_reader(), fcw_plan, 0)
      for addr, dat, _bus in sends:
        if addr == 0x1F4 and first is None:
          raw_decel = ((dat[2] & 0x0F) << 8) | dat[3]
          first = raw_decel * 0.004885 - 16.0
    self.assertAlmostEqual(first, -0.8, places=2)
    self.assertIsNone(CI.CC.decel_ramp)

  def test_brake_mode_has_hysteresis(self):
    p = CarControllerParams
    self.assertEqual(p.COAST_BRAKE_ACCEL, -0.7)
    self.assertEqual(p.BRAKE_ENTER_ACCEL, -0.7)
    self.assertEqual(p.BRAKE_EXIT_ACCEL, -0.3)
    self.assertAlmostEqual(p.BRAKE_EXIT_ACCEL - p.BRAKE_ENTER_ACCEL, 0.4)
    CI, CC = self._long_ci()
    # Coast zone: anything above the enter threshold is not braking, down to -0.6999.
    for a in (0.2, 0.0, -0.1, -0.3, -0.5, -0.6, -0.6999):
      CC.actuators.accel = a
      self.assertEqual({f[0] for f in self._brake_frames(CI, CC, 6)}, {0}, a)
    # Enter at COAST_BRAKE_ACCEL (just past it: CarControl.accel is float32, so -0.7 itself rounds above).
    CC.actuators.accel = -0.7002
    seq = self._brake_frames(CI, CC, 6)
    self.assertEqual({f[0] for f in seq}, {1})
    self.assertTrue(all(f[2] == p.BRAKE_TORQUE for f in seq))
    # Chatter around -0.7, and up to just below the exit threshold, stays in brake mode.
    for a in (-0.69, -0.71, -0.6, -0.7002, -0.5, -0.31, -0.3001, -0.8, -0.65):
      CC.actuators.accel = a
      seq = self._brake_frames(CI, CC, 4)
      self.assertEqual({f[0] for f in seq}, {1}, a)
      self.assertTrue(all(f[2] == p.BRAKE_TORQUE for f in seq), a)
    # Exit at >= BRAKE_EXIT_ACCEL (-0.3): a light request is enough, no need to get back to +0.05.
    CC.actuators.accel = -0.2999
    seq = self._brake_frames(CI, CC, 4)
    self.assertEqual({f[0] for f in seq}, {0})
    # The first torque frame is the ramp seed base(25 m/s) = 200 Nm plus one 5 Nm step, then the
    # target 200 - 540 * 0.2999 = 38.05 Nm, which is below the seed and passes at once.
    self.assertEqual([f[2] for f in seq][:2], [38.0, 38.0])
    # And it is not braking again until -0.7: -0.6 is now a normal coast request.
    for a in (0.0, -0.1, -0.3, -0.6, -0.6999):
      CC.actuators.accel = a
      self.assertEqual({f[0] for f in self._brake_frames(CI, CC, 4)}, {0}, a)
    CC.actuators.accel = -0.7002
    self.assertEqual({f[0] for f in self._brake_frames(CI, CC, 4)}, {1})

  def test_coast_zone_uses_no_friction_brake_and_floors_the_torque(self):
    p = CarControllerParams
    self.assertEqual(p.COAST_TORQUE_FLOOR, -60.0)
    self.assertEqual((p.DRAG_ENTER_OVERSPEED, p.DRAG_RELEASE_OVERSPEED, p.DRAG_LEAD_LOCKOUT, p.DRAG_LOCKOUT_ACCEL), (1.34, 0.335, 3.0, -0.6))
    self.assertAlmostEqual(p.DRAG_ENTER_OVERSPEED / 0.44704, 3.0, delta=0.01)  # 3 mph
    self.assertAlmostEqual(p.DRAG_RELEASE_OVERSPEED / 0.44704, 0.75, delta=0.01)  # 0.75 mph
    # Stays within the ECM minimum (-80..-92 Nm) and the panda minimum, and above BRAKE_TORQUE.
    self.assertGreater(p.COAST_TORQUE_FLOOR, p.BRAKE_TORQUE)
    self.assertGreaterEqual(p.COAST_TORQUE_FLOOR, p.MIN_TORQUE)
    for vego in (5.0, 15.0, 25.0, 30.0):
      with self.subTest(vego=vego):
        for a in (-0.05, -0.2, -0.4, -0.6, -0.69):
          CI, CC = self._long_ci(vego)
          CC.actuators.accel = a
          seq = self._brake_frames(CI, CC, 40)
          self.assertEqual({f[0] for f in seq}, {0}, a)  # no DECEL_REQ
          self.assertTrue(all(f[1] > 3.9 for f in seq), a)  # ACC_DECEL stays at the inactive sentinel
          want = self._coast_torque(vego, a)
          self.assertAlmostEqual(seq[-1][2], want, delta=0.25, msg=(vego, a))
          self.assertGreaterEqual(min(f[2] for f in seq), p.COAST_TORQUE_FLOOR)
    # At 25 m/s: -0.2 gives 92 Nm, -0.4 would be -16 Nm (inside the -35..-8 window, so -8 is sent),
    # -0.6 is clamped to the -60 Nm floor.
    for a, want in ((-0.2, 92.0), (-0.4, -8.0), (-0.6, -60.0), (-0.69, -60.0)):
      CI, CC = self._long_ci(25.0)
      CC.actuators.accel = a
      self.assertEqual(self._torques(CI, CC, 40)[-1], want, a)

  def _coast_torque(self, vego, accel):
    """Expected steady torque for a fresh controller (not in drag) outside brake mode, Ram HD."""
    p = CarControllerParams
    raw = torque_base(vego) + torque_gain(vego) * accel
    if vego >= p.DRAG_MIN_SPEED:
      return p.COAST_TORQUE_FLOOR if raw <= p.DRAG_ENTER_TORQUE else max(raw, p.DRAG_WINDOW_FLOOR)
    return max(raw, p.COAST_TORQUE_FLOOR)

  def test_recovery_from_the_coast_floor_ramps_from_minus_8_at_5_nm_per_frame(self):
    CI, CC = self._long_ci(25.0)
    CC.actuators.accel = -0.6
    self.assertEqual(self._torques(CI, CC, 40)[-1], -60.0)
    CC.actuators.accel = 0.0  # request back to zero: once the drag dwell is over the request ramps up from -8
    seq = self._after_exit(self._run_until(CI, CC, lambda: not CI.CC.drag) + self._torques(CI, CC, 100))
    self.assertEqual(seq[:4], [-3.0, 2.0, 7.0, 12.0])  # 250 Nm/s from -8, not a jump to the 200 Nm hold torque
    self.assertEqual(seq[41], 200.0)  # the ramp ends at the request (200 Nm)
    CC.actuators.accel = -0.6
    self._torques(CI, CC, 110)  # in drag again (accel -0.6 bypasses the lockout), past the dwell
    self.assertTrue(CI.CC.drag)
    CC.actuators.accel = 0.5  # 200 + 270 = 470 Nm: again -8 + 5 Nm per frame
    seq = self._after_exit(self._run_until(CI, CC, lambda: not CI.CC.drag) + self._torques(CI, CC, 8))
    self.assertEqual(seq[:3], [-3.0, 2.0, 7.0])

  def _run_until(self, CI, CC, cond, limit=400):
    """Like _torques but until cond() holds after a frame; returns every DAS_3 torque sent on the way."""
    out = []
    for _ in range(limit):
      out.extend(self._torques(CI, CC, 1))
      if cond():
        return out
    self.fail("condition not reached")

  def _after_exit(self, seq):
    """The part of a torque sequence from the first value that is not the -60 drag floor."""
    i = next(k for k, t in enumerate(seq) if t != -60.0)
    return seq[i:]

  def _apply_until(self, CI, CC, cond, limit=400):
    for n in range(limit):
      if cond():
        return n
      CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
    self.fail("condition not reached")

  # --- Ram HD drag-state torque window (vEgo >= 15 m/s, outside brake mode) ---
  # At 25 m/s raw = 200 + 540 * accel, so raw -35 Nm is accel -0.4352 and raw +20 Nm is accel -0.3333.
  # (CarControl.accel is float32, so the tests stay a hair away from the exact thresholds.)
  A_ENTER = -0.4360   # raw -35.4 Nm: enters drag
  A_NOT_ENTER = -0.4340  # raw -34.4 Nm: does not
  A_EXIT = -0.3320    # raw +20.7 Nm: leaves drag
  A_NOT_EXIT = -0.3350  # raw +19.1 Nm: stays

  def _step_torque(self, CI, CC, n=2):
    """Last DAS_3 torque after n controller frames."""
    return self._torques(CI, CC, n)[-1]

  def test_drag_constants(self):
    p = CarControllerParams
    self.assertEqual((p.DRAG_MIN_SPEED, p.DRAG_ENTER_TORQUE, p.DRAG_EXIT_TORQUE, p.DRAG_MIN_DWELL, p.DRAG_WINDOW_FLOOR),
                     (15.0, -35.0, 20.0, 1.0, -8.0))
    self.assertEqual(p.COAST_TORQUE_FLOOR, -60.0)
    self.assertEqual((p.BRAKE_ENTER_ACCEL, p.BRAKE_EXIT_ACCEL, p.TORQUE_RISE_RATE), (-0.7, -0.3, 250.0))

  def test_drag_window_is_never_requested(self):
    # Sweep the request down in 0.005 m/s^2 steps at several speeds: out of drag the torque is max(raw, -8)
    # and nothing between -60 and -8 is ever sent.
    for vego in (15.0, 20.0, 25.0, 30.0):
      with self.subTest(vego=vego):
        CI, CC = self._long_ci(vego)
        sent = []
        for i in range(121):
          CC.actuators.accel = 0.2 - 0.005 * i  # 0.2 -> -0.4 (stays out of brake mode)
          sent.extend(self._torques(CI, CC, 4))
        self.assertTrue(all(t == -60.0 or t >= -8.0 for t in sent), sorted({t for t in sent if -60.0 < t < -8.0}))
        self.assertTrue(-8.0 in sent)  # the clamp was used
    # Directly: raw -16 Nm (25 m/s, accel -0.4) goes out as -8, raw -7 as -7, raw 0 as 0.
    for a, want in ((-0.4, -8.0), (-0.3860, -8.0), (-0.3815, -6.0), (-0.3704, 0.0)):
      CI, CC = self._long_ci(25.0)
      CC.actuators.accel = a
      self.assertAlmostEqual(self._step_torque(CI, CC, 40), want, delta=0.3, msg=a)

  def test_drag_enters_at_minus_35_and_sends_the_floor(self):
    CI, CC = self._long_ci(25.0)
    CC.actuators.accel = self.A_NOT_ENTER
    self.assertAlmostEqual(self._step_torque(CI, CC, 20), -8.0, delta=0.01)
    self.assertFalse(CI.CC.drag)
    CC.actuators.accel = self.A_ENTER
    self.assertEqual(self._step_torque(CI, CC, 4), -60.0)
    self.assertTrue(CI.CC.drag)
    # No ramp into drag: the first frame at the threshold is already the floor.
    CI2, CC2 = self._long_ci(25.0)
    CC2.actuators.accel = -0.6
    self.assertEqual(self._torques(CI2, CC2, 2), [-60.0])

  def test_drag_hysteresis_holds_between_minus_35_and_plus_20(self):
    CI, CC = self._long_ci(25.0)
    CC.actuators.accel = self.A_ENTER
    self._torques(CI, CC, 120)  # in drag, dwell over
    self.assertTrue(CI.CC.drag)
    # Anything below +20 Nm stays in drag, including the old no-man's-land and small positive requests.
    for a in (-0.40, -0.38, -0.36, -0.34, self.A_NOT_EXIT):
      CC.actuators.accel = a
      self.assertEqual(self._torques(CI, CC, 6), [-60.0] * 3, a)
      self.assertTrue(CI.CC.drag)
    # Exit at >= +20 Nm: the request ramps up from -8 Nm (see the exit ramp tests) to the request.
    CC.actuators.accel = self.A_EXIT
    seq = self._torques(CI, CC, 60)
    self.assertFalse(CI.CC.drag)
    self.assertAlmostEqual(seq[-1], 200.0 + 540.0 * self.A_EXIT, delta=0.3)
    # Out of drag again: -8 clamp, and a request in the window does not re-enter until -35.
    CC.actuators.accel = -0.40
    self.assertEqual(self._step_torque(CI, CC, 4), -8.0)
    self.assertFalse(CI.CC.drag)
    CC.actuators.accel = self.A_ENTER  # (re-entry within 3 s of the exit is locked out, see the lockout test)
    self._apply_until(CI, CC, lambda: CI.CC.drag)
    self.assertEqual(self._step_torque(CI, CC, 4), -60.0)  # no dwell to enter
    self.assertTrue(CI.CC.drag)

  def test_drag_minimum_dwell_is_1_second(self):
    CI, CC = self._long_ci(25.0)
    CC.actuators.accel = -0.6
    CI.apply(CC.as_reader(), structs.CarControlSP(), 0)  # frame 0: enters drag
    self.assertTrue(CI.CC.drag)
    CC.actuators.accel = 0.0  # raw 200 Nm: far above the exit threshold
    held = 0
    while True:
      CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      if not CI.CC.drag:
        break
      held += 1
      self.assertLess(held, 200)
    # Frames 1..99 are inside the dwell (frame * 0.01 s < 1.0), frame 100 leaves.
    self.assertEqual(held, 99)
    # A request that stays in the hysteresis band is held beyond the dwell too.
    CI, CC = self._long_ci(25.0)
    CC.actuators.accel = self.A_ENTER
    self._torques(CI, CC, 300)
    self.assertTrue(CI.CC.drag)

  # --- Task 35: drag entry/exit by overspeed with no lead; lockout with a lead; exit ramp ---
  # Set speed 25 m/s unless a test says otherwise; overspeed = vEgo - set speed. At 25 m/s raw = 200 + 540 * accel.
  def _nolead_ci(self, over, accel=-0.4, vego=25.0, a_ego=-0.2):
    CI, CC = self._long_ci(vego)
    CC.hudControl.setSpeed = vego - over
    CC.hudControl.leadVisible = False
    CI.CS.out.aEgo = a_ego
    CC.actuators.accel = accel
    return CI, CC

  def test_nolead_drag_enters_only_at_3_mph_over_and_a_request_at_or_below_minus_8(self):
    MPH = 0.44704
    # 3 mph over and raw -16 Nm (accel -0.4): drag at once, no ramp into it.
    CI, CC = self._nolead_ci(3.0 * MPH + 0.01)
    self.assertEqual(self._torques(CI, CC, 2), [-60.0])
    self.assertTrue(CI.CC.drag)
    # A hair under 3 mph over: no drag, only the -8 floor.
    CI, CC = self._nolead_ci(3.0 * MPH - 0.01)
    self.assertEqual(self._step_torque(CI, CC, 40), -8.0)
    self.assertFalse(CI.CC.drag)
    # 3 mph over but the request is above -8 Nm (the controller does not want slowing): no drag, request as is.
    CI, CC = self._nolead_ci(3.0 * MPH + 0.01, accel=-0.3704)  # raw 0 Nm
    self.assertAlmostEqual(self._step_torque(CI, CC, 40), 0.0, delta=0.3)
    self.assertFalse(CI.CC.drag)
    # raw exactly around -8 Nm (accel -0.3852): -7.4 Nm no, -8.5 Nm yes
    CI, CC = self._nolead_ci(2.0, accel=-0.3830)
    self._torques(CI, CC, 10)
    self.assertFalse(CI.CC.drag)
    CC.actuators.accel = -0.3860
    self._torques(CI, CC, 4)
    self.assertTrue(CI.CC.drag)
    # And the planner's PI-inflated -0.43..-0.69 request does NOT enter drag below 3 mph over (the Task 34 bug).
    for over in (-1.0, 0.0, 0.3, 0.6, 1.0, 1.3):
      CI, CC = self._nolead_ci(over)
      sent = []
      for i in range(61):
        CC.actuators.accel = 0.2 - 0.015 * i  # 0.2 -> -0.7 (the friction brake starts at -0.7)
        if CC.actuators.accel <= -0.699:
          break
        sent.extend(self._torques(CI, CC, 4))
      self.assertFalse(CI.CC.drag, over)
      self.assertTrue(all(t >= -8.0 for t in sent), (over, min(sent)))

  def test_nolead_drag_holds_inside_the_3_mph_window(self):
    CI, CC = self._nolead_ci(1.5)
    self._torques(CI, CC, 10)
    self.assertTrue(CI.CC.drag)
    # Held for many seconds (well past the 1 s dwell) at any overspeed above 0.75 mph, with any request below
    # +20 Nm and whether or not the truck is decelerating.
    for over, a_ego in ((1.5, -0.3), (1.2, -0.1), (0.9, 0.2), (0.5, 0.3), (0.36, 0.1)):
      CC.hudControl.setSpeed = 25.0 - over
      CI.CS.out.aEgo = a_ego
      for accel in (-0.5, -0.4, -0.36, -0.34):  # raw -70 .. +16 Nm: all below the +20 Nm exit
        CC.actuators.accel = accel
        self.assertEqual(self._torques(CI, CC, 100), [-60.0] * 50, (over, a_ego, accel))
        self.assertTrue(CI.CC.drag)
    # Above 3 mph over it also holds (e.g. a set speed drop), request -60 the whole time.
    CC.hudControl.setSpeed = 25.0 - 4.0
    CI.CS.out.aEgo = -0.3
    self.assertEqual(self._torques(CI, CC, 300), [-60.0] * 150)

  def test_nolead_drag_releases_at_0_75_mph_over_while_decelerating(self):
    MPH = 0.44704
    CI, CC = self._nolead_ci(2.0)
    self._torques(CI, CC, 150)  # in drag, dwell over
    self.assertTrue(CI.CC.drag)
    # Still decelerating (aEgo < 0) just above the release speed: held. Just below it: released.
    CC.hudControl.setSpeed = 25.0 - (0.75 * MPH + 0.02)
    self._torques(CI, CC, 60)
    self.assertTrue(CI.CC.drag)
    CC.hudControl.setSpeed = 25.0 - (0.75 * MPH - 0.02)
    self._torques(CI, CC, 2)
    self.assertFalse(CI.CC.drag)
    # Released: no re-entry until 3 mph over again, just the -8 floor.
    self.assertEqual(self._step_torque(CI, CC, 40), -8.0)
    self.assertFalse(CI.CC.drag)
    # NOT decelerating (aEgo > 0) in the 0.75 mph band: stays in drag ...
    CI, CC = self._nolead_ci(2.0, a_ego=0.2)
    self._torques(CI, CC, 150)
    CC.hudControl.setSpeed = 25.0 - 0.2
    self._torques(CI, CC, 100)
    self.assertTrue(CI.CC.drag)
    # ... but at or below the set speed it releases whatever aEgo does (never fall back under it in drag).
    CC.hudControl.setSpeed = 25.0 + 0.01
    self._torques(CI, CC, 2)
    self.assertFalse(CI.CC.drag)
    # The release uses the filtered aEgo: one noisy positive sample does not hold it, a sustained one does.
    CI, CC = self._nolead_ci(2.0, a_ego=-0.2)
    self._torques(CI, CC, 150)
    CC.hudControl.setSpeed = 25.0 - 0.2
    CI.CS.out.aEgo = 0.3  # one sample
    CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
    CI.CS.out.aEgo = -0.2
    self._torques(CI, CC, 2)
    self.assertFalse(CI.CC.drag)

  def test_nolead_drag_still_leaves_at_plus_20_after_the_dwell(self):
    CI, CC = self._nolead_ci(2.0)
    CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
    self.assertTrue(CI.CC.drag)
    CC.actuators.accel = 0.0  # raw 200 Nm while still 2 m/s over: leave after the 1 s dwell
    held = 0
    while CI.CC.drag:
      CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      held += 1
      self.assertLess(held, 200)
    self.assertEqual(held, 100)

  def test_lead_keeps_the_minus_35_entry_with_a_3_second_lockout(self):
    CI, CC = self._long_ci(25.0)
    CC.hudControl.setSpeed = 25.0
    CC.hudControl.leadVisible = True
    CC.actuators.accel = self.A_ENTER
    self.assertEqual(self._step_torque(CI, CC, 4), -60.0)  # enters at raw -35 as before, with no overspeed
    self.assertTrue(CI.CC.drag)
    CC.actuators.accel = 0.0
    self._apply_until(CI, CC, lambda: not CI.CC.drag)  # exit after the 1 s dwell
    # Request back at -0.436 (raw -35.4): locked out for exactly 3.00 s after the exit.
    CC.actuators.accel = self.A_ENTER
    n = self._apply_until(CI, CC, lambda: CI.CC.drag)
    self.assertEqual(n, 300)
    # ... and meanwhile only the -8 floor is requested (never the -35..-8 window).
    CI, CC = self._long_ci(25.0)
    CC.hudControl.setSpeed = 25.0
    CC.hudControl.leadVisible = True
    CC.actuators.accel = self.A_ENTER
    self._torques(CI, CC, 4)
    CC.actuators.accel = 0.0
    self._apply_until(CI, CC, lambda: not CI.CC.drag)
    CC.actuators.accel = self.A_ENTER
    sent = []
    for _ in range(140):
      sent.extend(self._torques(CI, CC, 2))
    self.assertTrue(all(t >= -8.0 for t in sent))
    # A commanded accel <= -0.6 bypasses the lockout at once.
    CI, CC = self._long_ci(25.0)
    CC.hudControl.setSpeed = 25.0
    CC.hudControl.leadVisible = True
    CC.actuators.accel = self.A_ENTER
    self._torques(CI, CC, 4)
    CC.actuators.accel = 0.0
    self._apply_until(CI, CC, lambda: not CI.CC.drag)
    CC.actuators.accel = -0.5999  # a hair above: still locked
    self._torques(CI, CC, 20)
    self.assertFalse(CI.CC.drag)
    CC.actuators.accel = -0.6001
    self._torques(CI, CC, 2)
    self.assertTrue(CI.CC.drag)
    # No set speed known (setSpeed 0) behaves like a lead: the -35 entry and the lockout.
    CI, CC = self._long_ci(25.0)
    CC.hudControl.leadVisible = False
    CC.hudControl.setSpeed = 0.0
    CC.actuators.accel = self.A_NOT_ENTER
    self._torques(CI, CC, 20)
    self.assertFalse(CI.CC.drag)
    CC.actuators.accel = self.A_ENTER
    self._torques(CI, CC, 4)
    self.assertTrue(CI.CC.drag)

  def test_lockout_does_not_apply_without_a_window_exit(self):
    # Brake mode / disengage / gas clear the drag state without a window exit: no lockout afterwards.
    CI, CC = self._long_ci(25.0)
    CC.hudControl.setSpeed = 25.0
    CC.hudControl.leadVisible = True
    CC.actuators.accel = self.A_ENTER
    self._torques(CI, CC, 4)
    self.assertTrue(CI.CC.drag)
    CC.actuators.accel = -0.8
    self._brake_frames(CI, CC, 4)
    self.assertFalse(CI.CC.drag)
    CC.actuators.accel = -0.2999
    self._brake_frames(CI, CC, 4)
    CC.actuators.accel = self.A_ENTER
    self._torques(CI, CC, 4)
    self.assertTrue(CI.CC.drag)

  def test_nolead_has_no_lockout_between_overspeed_events(self):
    CI, CC = self._nolead_ci(2.0)
    self._torques(CI, CC, 150)
    CC.hudControl.setSpeed = 25.0 - 0.1
    self._torques(CI, CC, 4)
    self.assertFalse(CI.CC.drag)
    CC.hudControl.setSpeed = 25.0 - 1.5  # over again
    self._torques(CI, CC, 4)
    self.assertTrue(CI.CC.drag)

  def test_drag_exit_ramps_from_minus_8_at_250_nm_per_second(self):
    # Lead logic exit with a big request (raw 470 Nm): -3, 2, 7, ... 5 Nm per DAS_3 frame from -8, then it
    # reaches the request. The old behavior was -60 -> hold torque 200 -> +5 steps.
    CI, CC = self._long_ci(25.0)
    CC.actuators.accel = -0.6
    self._torques(CI, CC, 120)
    CC.actuators.accel = 0.5
    seq = self._after_exit(self._run_until(CI, CC, lambda: not CI.CC.drag) + self._torques(CI, CC, 200))
    self.assertEqual(seq[:3], [-3.0, 2.0, 7.0])
    diffs = np.diff(seq[:80])
    self.assertTrue(np.allclose(diffs, 5.0), diffs)  # 250 Nm/s all the way through the hold torque (200)
    self.assertEqual(seq[95], 470.0)
    # The peak torque slope: 5 Nm per 20 ms = 250 Nm/s, vs a 270+ Nm step before.
    self.assertLessEqual(float(np.max(np.diff(seq))), 5.0)
    # Overspeed release (no lead) ramps too: request 92 Nm (accel -0.2), released at 0.3 m/s over.
    CI, CC = self._nolead_ci(2.0)  # enters drag at accel -0.4 (raw -16 Nm)
    self._torques(CI, CC, 150)
    CC.actuators.accel = -0.2
    CC.hudControl.setSpeed = 25.0 - 0.3
    seq = self._after_exit(self._torques(CI, CC, 1) + self._torques(CI, CC, 80))
    self.assertEqual(seq[:3], [-3.0, 2.0, 7.0])
    self.assertAlmostEqual(seq[-1], 92.0, delta=0.3)
    self.assertFalse(CI.CC.drag_exit_ramp)  # the ramp is over once the request is reached

  def test_exit_ramp_is_cleared_by_brake_mode_gas_disengage_and_low_speed(self):
    for name in ("brake_mode", "gas", "longActive", "slow"):
      with self.subTest(name=name):
        CI, CC = self._long_ci(25.0)
        CC.actuators.accel = -0.6
        self._torques(CI, CC, 120)
        CC.actuators.accel = 0.5
        self._apply_until(CI, CC, lambda ci=CI: ci.CC.drag_exit_ramp)
        self.assertFalse(CI.CC.drag)
        if name == "brake_mode":
          CC.actuators.accel = -0.8
          self._brake_frames(CI, CC, 4)
        elif name == "gas":
          CI.CS.out.gasPressed = True
          self._torques(CI, CC, 2)
        elif name == "longActive":
          CC.longActive = False
          self._torques(CI, CC, 2)
        else:
          CI.CS.out.vEgo = 14.0
          self._torques(CI, CC, 2)
        self.assertFalse(CI.CC.drag_exit_ramp)

  def test_drag_is_off_below_15_mps_and_resets_when_speed_drops(self):
    p = CarControllerParams
    # Just under 15 m/s: the old behavior (request as is, floored at -60), no drag state, and the
    # -35..-8 Nm window is requested as before.
    CI, CC = self._long_ci(14.9)
    for a in (-0.1, -0.2, -0.25, -0.35):
      CC.actuators.accel = a
      want = max(torque_base(14.9) + torque_gain(14.9) * a, p.COAST_TORQUE_FLOOR)
      self.assertAlmostEqual(self._step_torque(CI, CC, 20), want, delta=0.3, msg=a)
      self.assertFalse(CI.CC.drag)
    CC.actuators.accel = -0.2  # raw -17 Nm at 14.9 m/s: sent as is (not -8)
    self.assertAlmostEqual(self._step_torque(CI, CC, 20), torque_base(14.9) - 0.2 * torque_gain(14.9), delta=0.3)
    # In drag at 25 m/s, then the speed falls below 15 m/s: state cleared, torque is the plain request.
    CI, CC = self._long_ci(25.0)
    CC.actuators.accel = -0.6
    self._torques(CI, CC, 20)
    self.assertTrue(CI.CC.drag)
    CI.CS.out.vEgo = 14.9
    CC.actuators.accel = 0.0
    self.assertAlmostEqual(self._torques(CI, CC, 2)[0], torque_base(14.9), delta=0.3)
    self.assertFalse(CI.CC.drag)
    # Back above 15 m/s it starts fresh (not in drag): a window request is clamped to -8.
    CI.CS.out.vEgo = 25.0
    CC.actuators.accel = -0.4
    self.assertEqual(self._step_torque(CI, CC, 40), -8.0)
    self.assertFalse(CI.CC.drag)
    # Exactly 15 m/s is inside the window logic.
    CI, CC = self._long_ci(15.0)
    CC.actuators.accel = -0.2  # base 55 - 72 = -17 Nm
    self.assertEqual(self._step_torque(CI, CC, 20), -8.0)

  def test_drag_is_ram_hd_only(self):
    # Ram 1500 also runs openpilot long on this path; it keeps the plain request (floored at -60).
    # Its DAS_3 has another address, so read the torque the controller seeded (what it sent).
    CP, CP_SP = _params(CAR.RAM_1500_5TH_GEN, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CI.CS.out.vEgo = 25.0
    CC = structs.CarControl()
    CC.enabled = True
    CC.longActive = True
    CC.actuators.longControlState = LongCtrlState.pid
    for a, want in ((-0.4, -16.0), (self.A_ENTER, 200.0 + 540.0 * self.A_ENTER), (-0.6, -60.0), (-0.1, 146.0),
                    (self.A_EXIT, 200.0 + 540.0 * self.A_EXIT)):
      CC.actuators.accel = a
      for _ in range(20):
        CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      self.assertAlmostEqual(CI.CC.torque_last, want, delta=0.3, msg=a)
      self.assertFalse(CI.CC.drag)

  def test_drag_clears_on_brake_mode_entry(self):
    CI, CC = self._long_ci(25.0)
    CC.actuators.accel = -0.6
    self._torques(CI, CC, 20)
    self.assertTrue(CI.CC.drag)
    CC.actuators.accel = -0.8  # friction brake
    seq = self._brake_frames(CI, CC, 4)
    self.assertEqual({f[0] for f in seq}, {1})
    self.assertFalse(CI.CC.drag)
    # Brake exit at -0.3 (raw +38 Nm): plain request, not drag.
    CC.actuators.accel = -0.2999
    self.assertEqual({f[0] for f in self._brake_frames(CI, CC, 4)}, {0})
    self.assertFalse(CI.CC.drag)
    # And a window request now is clamped to -8, so the old drag state is really gone.
    CC.actuators.accel = -0.4
    self.assertEqual(self._step_torque(CI, CC, 6), -8.0)

  def test_drag_clears_on_disengage_gas_override_and_brake_pedal(self):
    for name in ("longActive", "gas", "brake"):
      with self.subTest(name=name):
        CI, CC = self._long_ci(25.0)
        CC.actuators.accel = -0.6
        self._torques(CI, CC, 20)
        self.assertTrue(CI.CC.drag)
        if name == "longActive":
          CC.longActive = False
        elif name == "gas":
          CI.CS.out.gasPressed = True
        else:
          CI.CS.out.brakePressed = True
        self._torques(CI, CC, 4)
        self.assertFalse(CI.CC.drag)
        CC.longActive = True
        CI.CS.out.gasPressed = False
        CI.CS.out.brakePressed = False
        CC.actuators.accel = -0.4  # raw -16 Nm
        self.assertEqual(self._step_torque(CI, CC, 6), -8.0)
        self.assertFalse(CI.CC.drag)

  def test_stopping_still_brakes_with_the_old_light_decel(self):
    p = CarControllerParams
    CI, CC = self._long_ci(3.0)
    CC.actuators.longControlState = LongCtrlState.stopping
    CC.actuators.accel = -0.1
    seq = self._brake_frames(CI, CC, 6)
    self.assertEqual({f[0] for f in seq}, {1})
    self.assertTrue(all(f[2] == p.BRAKE_TORQUE for f in seq))
    self.assertAlmostEqual(seq[-1][1], p.STOPPING_BRAKE_ACCEL, delta=0.005)

  def test_brake_mode_decel_never_positive_inside_hysteresis_band(self):
    # The safety only accepts ACC_DECEL <= 0 (raw <= 3275) in brake mode.
    CI, CC = self._long_ci()
    CC.actuators.accel = -1.0
    self._brake_frames(CI, CC, 4)
    for a in (-0.9, -0.7, -0.5, -0.31, -0.3001):
      CC.actuators.accel = a
      seq = self._brake_frames(CI, CC, 4)
      self.assertTrue(all(f[0] == 1 and f[1] <= 0.0 for f in seq), (a, seq))
    CC.actuators.accel = -0.5
    seq = self._brake_frames(CI, CC, 2)
    self.assertAlmostEqual(seq[0][1], -0.5, delta=0.005)
    # Never positive anywhere, including a request above the exit threshold (not braking: sentinel).
    for a in (-0.2, 0.0, 0.3):
      CC.actuators.accel = a
      for f in self._brake_frames(CI, CC, 4):
        self.assertTrue(f[0] == 0 or f[1] <= 0.0)

  def test_brake_mode_resets_on_disengage_override_and_brake_pedal(self):
    def brake_then(change):
      CI, CC = self._long_ci()
      CC.actuators.accel = -1.0
      self._brake_frames(CI, CC, 4)
      self.assertTrue(CI.CC.brake_mode)
      change(CI, CC)
      self._brake_frames(CI, CC, 4)
      self.assertFalse(CI.CC.brake_mode)
      # Back in the normal state: -0.1 is a plain request, not braking.
      CI.CS.out.gasPressed = False
      CI.CS.out.brakePressed = False
      CI.CS.out.vEgo = 25.0
      CC.longActive = True
      CC.actuators.accel = -0.1
      seq = self._brake_frames(CI, CC, 4)
      self.assertEqual({f[0] for f in seq}, {0})
      self.assertEqual(seq[0][2], 146.0)  # a fresh engage starts from base(25 m/s) = 200 Nm, and -0.1 is below it

    brake_then(lambda CI, CC: setattr(CC, "longActive", False))
    brake_then(lambda CI, CC: setattr(CI.CS.out, "gasPressed", True))
    brake_then(lambda CI, CC: setattr(CI.CS.out, "brakePressed", True))

  def _raw_das3(self, CI, CC, n_apply):
    """Run n_apply controller frames and return the raw 8-byte DAS_3 payload of each frame sent."""
    out = []
    for _ in range(n_apply):
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      out.extend(bytes(dat) for addr, dat, _bus in sends if addr == 0x1F4)
    return out

  def _stop_ci(self, vego=3.0):
    CI, CC = self._long_ci(vego)
    CC.actuators.longControlState = LongCtrlState.stopping
    CC.actuators.accel = -0.5
    return CI, CC

  def test_no_standstill_or_go_bit_is_ever_sent(self):
    # DAS_3 ACC_STANDSTILL (bit 5) and ACC_GO (bit 6) live in byte 0. The panda rejects both.
    CI, CC = self._stop_ci(3.0)
    frames = []
    for v in (3.0, 1.5, 0.8, 0.3, 0.1, 0.0):
      CI.CS.out.vEgo = v
      CI.CS.out.standstill = bool(v == 0.0)
      frames += self._raw_das3(CI, CC, 40)
    CC.actuators.longControlState = LongCtrlState.pid
    CC.actuators.accel = 0.8
    frames += self._raw_das3(CI, CC, 200)
    CC.actuators.accel = -2.5
    frames += self._raw_das3(CI, CC, 40)
    self.assertGreater(len(frames), 200)
    self.assertTrue(all((f[0] & 0x60) == 0 for f in frames))

  def test_brakes_held_through_zero_with_no_handback(self):
    p = CarControllerParams
    CI, CC = self._stop_ci(2.0)
    # A stopping approach from 2 m/s down to a stop: DECEL_REQ stays 1, ACC stays active, decel never
    # positive, torque stays at the brake torque the whole way and at standstill.
    for v in np.linspace(2.0, 0.0, 41):
      CI.CS.out.vEgo = float(v)
      CI.CS.out.standstill = bool(v == 0.0)
      seq = self._brake_frames(CI, CC, 4)
      self.assertEqual({f[0] for f in seq}, {1}, v)
      self.assertTrue(all(f[1] <= 0.0 and f[2] == p.BRAKE_TORQUE for f in seq), v)
      self.assertEqual(self._das3(CI, CC)["ACC_ACTIVE"], 1)
    # Many seconds at standstill: still braking, still active.
    for _ in range(20):
      seq = self._brake_frames(CI, CC, 100)
      self.assertEqual({f[0] for f in seq}, {1})
    sig = self._das3(CI, CC)
    self.assertEqual(sig["ACC_ACTIVE"], 1)
    self.assertEqual(sig["ACC_DECEL_REQ"], 1)
    self.assertEqual(sig["ACC_STANDSTILL"], 0)
    self.assertEqual(sig["ACC_GO"], 0)

  def test_stop_hold_decel_is_firm_and_ramped_in(self):
    p = CarControllerParams
    self.assertTrue(-1.5 <= p.STOP_HOLD_DECEL <= -1.0)
    self.assertGreaterEqual(p.STOP_HOLD_DECEL, p.ACCEL_MIN)
    CI, CC = self._stop_ci(0.0)
    CI.CS.out.standstill = True
    seq = self._brake_frames(CI, CC, 300)
    decels = [f[1] for f in seq]
    # Starts at the planner request (-0.5), grows at STOP_HOLD_JERK, then sits on the hold decel.
    self.assertAlmostEqual(decels[0], -0.5 - p.STOP_HOLD_JERK * 0.01, delta=0.01)
    self.assertTrue(all(b <= a + 0.005 for a, b in zip(decels, decels[1:], strict=False)))
    self.assertTrue(all(abs(b - a) <= p.STOP_HOLD_JERK * 0.02 + 0.01 for a, b in zip(decels, decels[1:], strict=False)))
    self.assertAlmostEqual(decels[-1], p.STOP_HOLD_DECEL, delta=0.005)
    # A deeper planner stopAccel (-2.0) does not make the hold harder.
    CC.actuators.accel = -2.0
    self.assertAlmostEqual(self._brake_frames(CI, CC, 20)[-1][1], p.STOP_HOLD_DECEL, delta=0.005)
    # Panda limits: -3.5 <= decel <= 0, torque <= 0 with the brake request.
    self.assertGreaterEqual(p.STOP_HOLD_DECEL, -3.5)
    self.assertLessEqual(p.BRAKE_TORQUE, 0.0)
    self.assertGreaterEqual(p.BRAKE_TORQUE, p.MIN_TORQUE)

  def test_hold_releases_when_planner_asks_to_drive_off(self):
    p = CarControllerParams
    CI, CC = self._stop_ci(0.0)
    CI.CS.out.standstill = True
    self._brake_frames(CI, CC, 300)
    self.assertTrue(CI.CC.stop_hold)
    # LongControl leaves stopping but the request is still not a go: the hold stays on.
    CC.actuators.longControlState = LongCtrlState.pid
    for a in (-0.5, -0.1, 0.0, 0.09):
      CC.actuators.accel = a
      seq = self._brake_frames(CI, CC, 6)
      self.assertEqual({f[0] for f in seq}, {1}, a)
      self.assertAlmostEqual(seq[-1][1], p.STOP_HOLD_DECEL, delta=0.005)
    # A start request: brake request released at once, torque restarts at base(0) + one step, no resume press.
    CC.actuators.accel = 0.3
    seq = self._brake_frames(CI, CC, 8)
    self.assertEqual({f[0] for f in seq}, {0})
    self.assertFalse(CI.CC.stop_hold)
    self.assertFalse(CI.CC.brake_mode)
    base0 = torque_base(0.0)
    self.assertEqual([f[2] for f in seq][:3], [base0 + 5.0, base0 + 10.0, base0 + 15.0])
    self.assertAlmostEqual(seq[0][1], p.INACTIVE_DECEL, delta=0.01)
    # No resume cruise button is queued by the controller for this.
    _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
    self.assertFalse(any(m[0] == 0x23B for m in sends))

  def test_hold_does_not_release_while_still_stopping(self):
    CI, CC = self._stop_ci(0.0)
    CI.CS.out.standstill = True
    CC.actuators.accel = 0.5  # a stray positive request in the stopping state must not release the brake
    seq = self._brake_frames(CI, CC, 60)
    self.assertEqual({f[0] for f in seq}, {1})
    self.assertTrue(CI.CC.stop_hold)

  def test_hold_dropped_when_rolling_and_normal_brake_logic_resumes(self):
    p = CarControllerParams
    CI, CC = self._stop_ci(0.0)
    CI.CS.out.standstill = True
    self._brake_frames(CI, CC, 300)
    self.assertTrue(CI.CC.stop_hold)
    CI.CS.out.standstill = False
    CI.CS.out.vEgo = p.STOP_HOLD_EXIT_SPEED + 0.5
    CC.actuators.longControlState = LongCtrlState.pid
    CC.actuators.accel = -0.5
    seq = self._brake_frames(CI, CC, 4)
    self.assertFalse(CI.CC.stop_hold)
    # Still in brake mode by hysteresis (-0.5 is inside the -0.7/-0.3 band), at the planner's request.
    self.assertEqual({f[0] for f in seq}, {1})
    self.assertAlmostEqual(seq[-1][1], -0.5, delta=0.005)

  def test_hold_enters_only_when_stopping_and_stopped(self):
    p = CarControllerParams
    # Stopped but LongControl pid (e.g. a planner request to creep): no latch, normal logic.
    CI, CC = self._long_ci(0.0)
    CI.CS.out.standstill = True
    CC.actuators.accel = 0.2
    self._brake_frames(CI, CC, 6)
    self.assertFalse(CI.CC.stop_hold)
    # Stopping but still moving: stopping brake only, no hold.
    CI, CC = self._stop_ci(p.STOP_HOLD_ENTER_SPEED + 0.2)
    seq = self._brake_frames(CI, CC, 40)
    self.assertFalse(CI.CC.stop_hold)
    self.assertAlmostEqual(seq[-1][1], -0.5, delta=0.005)

  def test_hold_clears_on_disengage_gas_override_and_brake_pedal(self):
    p = CarControllerParams

    def held(change):
      CI, CC = self._stop_ci(0.0)
      CI.CS.out.standstill = True
      self._brake_frames(CI, CC, 300)
      self.assertTrue(CI.CC.stop_hold)
      change(CI, CC)
      self._brake_frames(CI, CC, 4)
      self.assertFalse(CI.CC.stop_hold)
      self.assertFalse(CI.CC.brake_mode)
      return CI, CC

    CI, CC = held(lambda CI, CC: setattr(CC, "longActive", False))
    sig = self._das3(CI, CC)
    self.assertEqual((sig["ACC_ACTIVE"], sig["ACC_DECEL_REQ"], sig["ENGINE_TORQUE_REQUEST"]), (0, 0, 0))
    self.assertAlmostEqual(sig["ACC_DECEL"], p.INACTIVE_DECEL, places=3)
    CI, CC = held(lambda CI, CC: setattr(CI.CS.out, "brakePressed", True))
    sig = self._das3(CI, CC)
    self.assertEqual((sig["ACC_ACTIVE"], sig["ACC_DECEL_REQ"]), (0, 0))
    CI, CC = held(lambda CI, CC: setattr(CI.CS.out, "gasPressed", True))
    sig = self._das3(CI, CC)
    self.assertEqual((sig["ACC_ACTIVE"], sig["ACC_DECEL_REQ"], sig["ENGINE_TORQUE_REQUEST"]), (1, 0, p.GAS_OVERRIDE_TORQUE))
    # After a disengage, a fresh engage does not come back braking.
    CI, CC = held(lambda CI, CC: setattr(CC, "longActive", False))
    CC.longActive = True
    CC.actuators.longControlState = LongCtrlState.pid
    CC.actuators.accel = 0.2
    CI.CS.out.standstill = False
    CI.CS.out.vEgo = 10.0
    self.assertEqual({f[0] for f in self._brake_frames(CI, CC, 6)}, {0})

  def _cc_at(self, CI, CC, v, accel, state=LongCtrlState.pid, n=50):
    CI.CS.out.vEgo = float(v)
    CC.actuators.accel = float(accel)
    CC.actuators.longControlState = state
    return self._brake_frames(CI, CC, n)

  def test_low_speed_brake_mode_has_no_coast_exit(self):
    p = CarControllerParams
    self.assertAlmostEqual(p.LOW_SPEED_BRAKE_SPEED, 2.24, places=2)  # 5 mph
    CI, CC = self._long_ci(10.0)
    CC.actuators.accel = -1.0
    self._brake_frames(CI, CC, 10)
    self.assertTrue(CI.CC.brake_mode)
    # Above 5 mph the -0.3 exit still works.
    seq = self._cc_at(CI, CC, 3.0, -0.2, n=10)
    self.assertEqual({f[0] for f in seq}, {0})
    # Below 5 mph, in brake mode, requests from -0.29 up to +0.09 keep the brake on, at least -0.3.
    CI, CC = self._long_ci(10.0)
    CC.actuators.accel = -1.0
    self._brake_frames(CI, CC, 10)
    for a in (-0.29, -0.25, -0.1, 0.0, 0.09):
      seq = self._cc_at(CI, CC, 1.0, a, n=10)
      self.assertEqual({f[0] for f in seq}, {1}, a)
      self.assertTrue(all(f[1] <= p.LOW_SPEED_BRAKE_DECEL + 0.005 for f in seq), (a, seq))
      self.assertTrue(all(f[2] == p.BRAKE_TORQUE for f in seq))
    # The planner's own request passes when it is deeper than the floor, and no step up to the hold.
    seq = self._cc_at(CI, CC, 1.0, -0.6, n=10)
    self.assertAlmostEqual(seq[-1][1], -0.6, delta=0.005)
    self.assertFalse(CI.CC.stop_hold)
    # A drive-off request releases it.
    seq = self._cc_at(CI, CC, 1.0, 0.1, n=10)
    self.assertEqual({f[0] for f in seq}, {0})
    # Back to coast: not in brake mode any more, so -0.2 under 5 mph is a plain request again.
    seq = self._cc_at(CI, CC, 1.0, -0.2, n=10)
    self.assertEqual({f[0] for f in seq}, {0})

  def test_low_speed_brake_clears_on_override_and_disengage(self):
    for change in (lambda CI, CC: setattr(CC, "longActive", False),
                   lambda CI, CC: setattr(CI.CS.out, "gasPressed", True),
                   lambda CI, CC: setattr(CI.CS.out, "brakePressed", True)):
      CI, CC = self._long_ci(10.0)
      CC.actuators.accel = -1.0
      self._brake_frames(CI, CC, 10)
      self._cc_at(CI, CC, 1.0, -0.4, n=10)
      self.assertTrue(CI.CC.brake_mode)
      change(CI, CC)
      self._brake_frames(CI, CC, 4)
      self.assertFalse(CI.CC.brake_mode)
      self.assertFalse(CI.CC.stop_hold)

  def test_hold_ramps_in_only_when_actually_stopped_and_slowly(self):
    p = CarControllerParams
    self.assertAlmostEqual(p.STOP_HOLD_JERK, 0.5)
    CI, CC = self._long_ci(10.0)
    CC.actuators.accel = -1.0
    self._brake_frames(CI, CC, 10)
    # Rolling at 0.5 m/s in brake mode: gentle -0.3, no hold.
    seq = self._cc_at(CI, CC, 0.5, -0.25, n=100)
    self.assertFalse(CI.CC.stop_hold)
    self.assertTrue(all(abs(f[1] + 0.3) < 0.005 for f in seq))
    # Stopped (vEgo < 0.12): ramp from the applied -0.3 to -1.2 at <= 0.5 m/s^3 (about 1.8 s).
    seq = self._cc_at(CI, CC, 0.0, -0.25, n=300)
    self.assertTrue(CI.CC.stop_hold)
    d = [f[1] for f in seq]
    self.assertAlmostEqual(d[0], -0.3, delta=0.01)
    self.assertAlmostEqual(d[-1], p.STOP_HOLD_DECEL, delta=0.005)
    step = max(abs(b - a) for a, b in zip(d, d[1:], strict=False))
    self.assertLessEqual(step, 0.5 * 0.02 + 0.006)  # one raw ACC_DECEL step is 0.0049
    n_ramp = next(i for i, x in enumerate(d) if x <= p.STOP_HOLD_DECEL + 0.005)
    self.assertTrue(80 <= n_ramp <= 100, n_ramp)  # DAS_3 frames: 50 Hz, so 1.6 to 2.0 s
    self.assertTrue(all(f[0] == 1 and f[2] == p.BRAKE_TORQUE for f in seq))

  def test_stopping_request_engages_brake_mode_from_coast_under_5mph(self):
    p = CarControllerParams
    CI, CC = self._long_ci(1.5)
    # Coast (no brake mode) at 3 mph, then LongControl asks to stop: friction brake on, brake mode set.
    seq = self._cc_at(CI, CC, 1.5, -0.1, n=10)
    self.assertEqual({f[0] for f in seq}, {0})
    self.assertFalse(CI.CC.brake_mode)
    seq = self._cc_at(CI, CC, 1.4, -0.1, state=LongCtrlState.stopping, n=10)
    self.assertEqual({f[0] for f in seq}, {1})
    self.assertTrue(CI.CC.brake_mode)
    self.assertTrue(all(f[1] <= p.LOW_SPEED_BRAKE_DECEL + 0.005 for f in seq))
    # Planner leaves stopping with a tiny request: still braking (low-speed no-exit rule).
    seq = self._cc_at(CI, CC, 0.4, -0.05, n=10)
    self.assertEqual({f[0] for f in seq}, {1})

  def test_replay_route15_1240_stop_keeps_brake_on_to_standstill(self):
    # (vEgo m/s, planner accel) every 0.5 s from route 15 rlog 12:40:36 to 12:40:50, then a continued
    # stop. The old rule released the brake at 12:40:48.54 (request -0.299, 0.5 m/s) and the truck crept.
    p = CarControllerParams
    log = [(9.48, -1.625), (8.62, -1.63), (7.84, -1.50), (7.04, -1.399), (6.27, -1.234), (5.60, -1.061), (5.01, -0.886),
           (4.53, -0.719), (4.14, -0.585), (3.84, -0.474), (3.52, -0.399), (3.25, -0.377), (3.02, -0.384), (2.79, -0.398),
           (2.58, -0.432), (2.40, -0.474), (2.25, -0.503), (1.99, -0.478), (1.79, -0.455), (1.60, -0.505), (1.36, -0.476),
           (1.17, -0.396), (1.01, -0.363), (0.86, -0.321), (0.69, -0.318), (0.52, -0.301), (0.49, -0.299), (0.47, -0.297),
           (0.50, -0.294), (0.52, -0.293), (0.58, -0.299), (0.63, -0.307), (0.72, -0.325), (0.82, -0.346), (1.00, -0.413)]
    CI, CC = self._long_ci(log[0][0])
    CC.actuators.accel = log[0][1]
    self._brake_frames(CI, CC, 10)
    entered = False
    for v, a in log:
      seq = self._cc_at(CI, CC, v, a, n=50)
      entered = entered or CI.CC.brake_mode
      # Brake request on the whole way, ACC_DECEL never positive, never softer than -0.3 once under 5 mph.
      self.assertEqual({f[0] for f in seq}, {1}, (v, a))
      self.assertTrue(all(f[1] <= 0.0 for f in seq))
      if v < p.LOW_SPEED_BRAKE_SPEED:
        self.assertTrue(all(f[1] <= p.LOW_SPEED_BRAKE_DECEL + 0.005 for f in seq), (v, a, seq[:2]))
    self.assertTrue(entered)
    # And the truck keeps decelerating to a stop: request still -0.25, then stopped -> firm hold.
    for v, a in ((0.4, -0.25), (0.2, -0.2), (0.1, -0.2), (0.0, -0.2)):
      seq = self._cc_at(CI, CC, v, a, n=50)
      self.assertEqual({f[0] for f in seq}, {1}, (v, a))
    seq = self._cc_at(CI, CC, 0.0, -0.2, n=300)
    self.assertAlmostEqual(seq[-1][1], p.STOP_HOLD_DECEL, delta=0.005)
    self.assertTrue(CI.CC.stop_hold)

  def test_acc_available_follows_cruise_main(self):
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CI.CS.out.vEgo = 25.0
    CC = structs.CarControl()
    CC.enabled = True
    CC.actuators.accel = 1.0
    CC.actuators.longControlState = LongCtrlState.pid

    for main_on, long_active in ((True, True), (False, True), (True, False), (False, False)):
      with self.subTest(main_on=main_on, long_active=long_active):
        CI.CS.stock_acc_available = main_on
        CI.CS.out.cruiseState.available = not main_on  # must not be used for our ACC_AVAILABLE bit
        CC.longActive = long_active
        sig = self._das3(CI, CC)
        self.assertEqual(sig["ACC_AVAILABLE"], int(main_on))

  def test_controller_torque_and_brake(self):
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])

    CI.CS.out.vEgo = 25.0
    CC = structs.CarControl()
    CC.enabled = True
    CC.longActive = True
    # 0.2 m/s^2 is under the planner cap, so the request is the line, not the clip.
    CC.actuators.accel = 0.2
    CC.actuators.longControlState = LongCtrlState.pid
    sig = self._settled_das3(CI, CC)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST"], 200.0 + 540.0 * 0.2)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST_MAX"], 1)
    self.assertEqual(sig["DISABLE_FUEL_SHUTOFF"], 1)
    self.assertEqual(sig["GR_MAX_REQ"], 0)
    self.assertAlmostEqual(sig["ACC_DECEL"], CarControllerParams.INACTIVE_DECEL, places=3)
    self.assertEqual(sig["ACC_DECEL_REQ"], 0)
    self.assertLessEqual(sig["ENGINE_TORQUE_REQUEST"], CarControllerParams.MAX_TORQUE_CMD)

    # At the 2.0 m/s^2 controller clip the line is 1280 Nm at 25 m/s. The command cap holds it at 720.
    CC.actuators.accel = 5.0
    sig = self._settled_das3(CI, CC)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST"], CarControllerParams.MAX_TORQUE_CMD)
    self.assertLess(sig["ENGINE_TORQUE_REQUEST"], CarControllerParams.MAX_TORQUE)

    CC.actuators.accel = -2.5
    sig = self._das3(CI, CC)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST"], CarControllerParams.BRAKE_TORQUE)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST_MAX"], 1)
    self.assertAlmostEqual(sig["ACC_DECEL"], -2.5, places=2)
    self.assertEqual(sig["ACC_DECEL_REQ"], 1)
    self.assertEqual(sig["GR_MAX_REQ"], 4)

    CC.actuators.accel = -1.0
    sig = self._das3(CI, CC)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST"], CarControllerParams.BRAKE_TORQUE)
    self.assertEqual(sig["GR_MAX_REQ"], 0)
    self.assertEqual(sig["ACC_DECEL_REQ"], 1)

    # Brake mode is held until the request is back at BRAKE_EXIT_ACCEL (-0.3).
    CC.actuators.accel = -0.5
    sig = self._das3(CI, CC)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST"], CarControllerParams.BRAKE_TORQUE)
    self.assertEqual(sig["ACC_DECEL_REQ"], 1)
    # Above it the command is back on the torque line (0.1 m/s^2: 254 Nm).
    CC.actuators.accel = 0.1
    sig = self._settled_das3(CI, CC)
    self.assertAlmostEqual(sig["ENGINE_TORQUE_REQUEST"], 200.0 + 540.0 * 0.1, delta=0.25)
    self.assertEqual(sig["ACC_DECEL_REQ"], 0)
    self.assertEqual(sig["ACC_DECEL_REQ"], 0)
    self.assertEqual(sig["GR_MAX_REQ"], 0)
    self.assertAlmostEqual(sig["ACC_DECEL"], CarControllerParams.INACTIVE_DECEL, places=3)

  def test_gas_override_keeps_acc_at_coast(self):
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CI.CS.out.vEgo = 25.0
    CI.CS.out.gasPressed = True

    CC = structs.CarControl()
    CC.enabled = True
    CC.longActive = False
    CC.actuators.accel = 1.5
    sig = self._das3(CI, CC)
    self.assertEqual(sig["ACC_ACTIVE"], 1)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST"], CarControllerParams.GAS_OVERRIDE_TORQUE)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST_MAX"], 0)
    self.assertEqual(sig["DISABLE_FUEL_SHUTOFF"], 0)
    self.assertEqual(sig["ACC_DECEL_REQ"], 0)
    self.assertEqual(sig["GR_MAX_REQ"], 0)
    self.assertAlmostEqual(sig["ACC_DECEL"], CarControllerParams.INACTIVE_DECEL, places=3)

  def test_brake_pedal_drops_acc_and_low_speed_is_not_handed_back(self):
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CI.CS.out.vEgo = 25.0
    CI.CS.out.brakePressed = True

    CC = structs.CarControl()
    CC.enabled = True
    CC.longActive = True
    CC.actuators.accel = 1.5
    sig = self._das3(CI, CC)
    self.assertEqual(sig["ACC_ACTIVE"], 0)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST"], 0)

    # Below the old 1 m/s handback speed ACC stays active and keeps commanding.
    CI.CS.out.brakePressed = False
    CI.CS.out.vEgo = 0.5
    CC.actuators.longControlState = LongCtrlState.pid
    sig = self._das3(CI, CC)
    self.assertEqual(sig["ACC_ACTIVE"], 1)
    self.assertEqual(sig["ENGINE_TORQUE_REQUEST_MAX"], 1)

  def test_das5_matches_stock_idle(self):
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CI.CS.out.vEgo = 24.6  # ~55 mph
    CC = structs.CarControl()
    CC.enabled = True
    CC.longActive = True
    CC.actuators.accel = 0.0
    _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
    das5 = [msg for msg in sends if msg[0] == 0x271]
    self.assertEqual(len(das5), 1)
    dat = das5[0][1]
    self.assertEqual(dat[0], 0x1C)   # FCW_STATE=1, FCW_DISTANCE=3
    self.assertEqual(dat[4:6], b"\x00\x00")  # wheel torque raw 0, not 0 Nm
    self.assertEqual(dat[6], 0)
    self.assertEqual(dat[7], 0xFF)

  def test_stock_long_does_not_send_das3(self):
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=False)
    CI = CarInterface(CP, CP_SP)
    CC = structs.CarControl()
    CC.enabled = True
    CC.longActive = True
    CC.actuators.accel = 1.0
    _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
    self.assertFalse(any(msg[0] == 0x1F4 for msg in sends))


def _crc8_j1850(data: bytes) -> int:
  # CRC-8 SAE J1850: poly 0x1D, init 0xFF, final XOR 0xFF. Written out here on purpose, independent of the packer.
  crc = 0xFF
  for b in data:
    crc ^= b
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ 0xFF


# Real steering-wheel button frames (0x23A, bus 0) from the 2020 Ram 2500 logs: idle, ACC_OnOff, ACC_Decel, ACC_Accel.
REAL_FRAMES = {
  "idle": ["009055", "00a01f", "00b0d2", "00c08b"],
  "on_off": ["8060e3", "80702e", "808051", "80909c"],
  "decel": ["08f09b", "0800e4", "081029", "082063"],
  "accel": ["044080", "04504d", "046007", "0470ca"],
}
BTN_SIGNALS = ("ACC_Cancel", "ACC_Distance_Dec", "ACC_Accel", "ACC_Decel", "ACC_Resume", "Cruise_OnOff", "ACC_OnOff", "ACC_Distance_Inc")
SET_MASK = 0x1C  # ACC_Accel | ACC_Decel | ACC_Resume in byte 0


def _fingerprint_hd_buttons_0x23a():
  fingerprint = gen_empty_fingerprint()
  fingerprint[0][0x23A] = 8
  return fingerprint


class TestChryslerCruiseButtonMirror(unittest.TestCase):
  """Ram HD long: the panda does not forward the wheel buttons to the stock ACC module, so openpilot
  sends a copy of every real frame, with SET cleared and the real counter."""

  def setUp(self):
    self.packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])

  def _real(self, byte0, byte1, counter):
    """Signal values of a real frame, as the CarState parser reports them."""
    parser = CANParser("chrysler_ram_hd_generated", [("CRUISE_BUTTONS", 50)], 0)
    values = {sig: (byte0 >> bit) & 1 for sig, bit in zip(BTN_SIGNALS[:7], (0, 1, 2, 3, 4, 6, 7), strict=True)}
    values["ACC_Distance_Inc"] = byte1 & 1
    values["ACC_Buttons_Spare_5"] = (byte0 >> 5) & 1
    values["ACC_Buttons_Spare_9"] = (byte1 >> 1) & 7
    values["COUNTER"] = counter
    # two frames: the parser drops the first one when its counter is not the expected one
    parser.update([(0, [self.packer.make_can_msg("CRUISE_BUTTONS", 0, {**values, "COUNTER": (counter - 1) % 16}),
                        self.packer.make_can_msg("CRUISE_BUTTONS", 0, values)])])
    return {sig: parser.vl["CRUISE_BUTTONS"][sig] for sig in chryslercan.CRUISE_BUTTON_SIGNALS}

  def _mirror(self, byte0, byte1, counter, cancel=False):
    real = self._real(byte0, byte1, counter)
    addr, dat, bus = chryslercan.create_cruise_buttons_mirror(self.packer, "CRUISE_BUTTONS", 2, real, cancel)
    self.assertEqual((addr, bus, len(dat)), (0x23A, 2, 3))
    return dat

  def test_dbc_signals_cover_every_bit_but_the_checksum(self):
    # byte 0 is fully named, byte 1 low nibble and the counter nibble, byte 2 is the checksum
    parser = CANParser("chrysler_ram_hd_generated", [("CRUISE_BUTTONS", 50)], 0)
    self.assertEqual(set(parser.vl["CRUISE_BUTTONS"]), set(chryslercan.CRUISE_BUTTON_SIGNALS) | {"CHECKSUM"})

  def test_mask_clears_set_bits_for_every_byte0_value(self):
    for byte0 in range(256):
      for byte1_low in (0, 1, 2, 7, 0xF):
        with self.subTest(byte0=byte0, byte1_low=byte1_low):
          dat = self._mirror(byte0, byte1_low, counter=5)
          self.assertEqual(dat[0], byte0 & ~SET_MASK & 0xFF)
          self.assertEqual(dat[1] & 0x0F, byte1_low)
          self.assertEqual(dat[1] >> 4, 5)
          self.assertEqual(dat[2], _crc8_j1850(dat[:2]))

  def test_cancel_is_added_and_everything_else_kept(self):
    for byte0 in range(256):
      dat = self._mirror(byte0, 1, counter=9, cancel=True)
      self.assertEqual(dat[0], (byte0 & ~SET_MASK & 0xFF) | 0x01)
      self.assertEqual(dat[1], 0x91)
      self.assertEqual(dat[2], _crc8_j1850(dat[:2]))

  def test_real_log_frames(self):
    for name, frames in REAL_FRAMES.items():
      for hexdat in frames:
        real = bytes.fromhex(hexdat)
        self.assertEqual(real[2], _crc8_j1850(real[:2]), (name, hexdat))  # the log frames carry this checksum
        dat = self._mirror(real[0], real[1] & 0x0F, real[1] >> 4)
        with self.subTest(name=name, real=hexdat):
          if name in ("idle", "on_off"):
            # nothing to clear: the copy is the real frame, bit for bit
            self.assertEqual(dat, real)
          else:
            # accel/decel: SET cleared, same counter, new checksum
            self.assertEqual(dat[0], 0)
            self.assertEqual(dat[1], real[1])
            self.assertEqual(dat[2], _crc8_j1850(bytes([0, real[1]])))

  def test_counter_follows_the_real_frame_exactly(self):
    for counter in range(16):
      dat = self._mirror(0x80, 0, counter)
      self.assertEqual(dat[1] >> 4, counter)

  def _hd_long(self, fingerprint=None):
    fingerprint = fingerprint or _fingerprint_hd_buttons_0x23a()
    CP = CarInterface.get_params(CAR.RAM_HD_5TH_GEN, fingerprint, [], alpha_long=True, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.RAM_HD_5TH_GEN, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    return CI

  def _real_frame(self, byte0, counter, byte1_low=0):
    values = {sig: (byte0 >> bit) & 1 for sig, bit in zip(BTN_SIGNALS[:7], (0, 1, 2, 3, 4, 6, 7), strict=True)}
    values["ACC_Distance_Inc"] = byte1_low & 1
    values["ACC_Buttons_Spare_9"] = (byte1_low >> 1) & 7
    values["COUNTER"] = counter
    return self.packer.make_can_msg("CRUISE_BUTTONS", 0, values)

  def _cycle(self, CI, frames, CC=None):
    """One controller cycle: the real frames of this cycle arrive, then the controller runs. Returns the 0x23A sends."""
    CI.update([(0, frames)] if frames else [])
    _, sends = CI.apply((CC or structs.CarControl()).as_reader(), structs.CarControlSP(), 0)
    return [msg for msg in sends if msg[0] == 0x23A]

  def test_one_copy_per_real_frame_with_the_real_counter(self):
    CI = self._hd_long()
    counter = 0
    for cycle in range(60):
      real = []
      if cycle % 2 == 0:  # 50 Hz real frames on a 100 Hz control loop
        counter = (counter + 1) % 16
        real = [self._real_frame(0x80 if counter == 3 else 0, counter)]
      out = self._cycle(CI, real)
      if not real:
        self.assertEqual(out, [])
        continue
      self.assertEqual(len(out), 1, cycle)
      addr, dat, bus = out[0]
      self.assertEqual(bus, 2)
      self.assertEqual(dat[1] >> 4, counter)
      self.assertEqual(dat[0], 0x80 if counter == 3 else 0)
      self.assertEqual(dat[2], _crc8_j1850(dat[:2]))

  def test_two_real_frames_in_one_cycle_give_two_copies_in_order(self):
    CI = self._hd_long()
    self._cycle(CI, [self._real_frame(0, 1)])
    out = self._cycle(CI, [self._real_frame(0, 2), self._real_frame(0x80, 3)])
    self.assertEqual([(d[0], d[1] >> 4) for _, d, _ in out], [(0, 2), (0x80, 3)])

  def test_set_buttons_never_reach_the_stock_module(self):
    CI = self._hd_long()
    counter = 0
    for byte0 in (0x04, 0x08, 0x10, 0x0C, 0x14, 0x1C, 0x84, 0x48, 0x15):
      counter = (counter + 1) % 16
      out = self._cycle(CI, [self._real_frame(byte0, counter)])
      for _, dat, _ in out:
        self.assertEqual(dat[0] & SET_MASK, 0, hex(byte0))
        self.assertEqual(dat[0], byte0 & ~SET_MASK & 0xFF)

  def test_cancel_onoff_and_distance_pass_through(self):
    CI = self._hd_long()
    counter = 0
    cases = {0x01: (0x01, 0), 0x80: (0x80, 0), 0x40: (0x40, 0), 0x02: (0x02, 0), 0x00: (0x00, 1), 0xC1: (0xC1, 1)}
    for byte0, (want0, byte1_low) in cases.items():
      counter = (counter + 1) % 16
      out = self._cycle(CI, [self._real_frame(byte0, counter, byte1_low)])
      self.assertEqual(len(out), 1)
      self.assertEqual(out[0][1][0], want0)
      self.assertEqual(out[0][1][1] & 0x0F, byte1_low)

  def test_stock_cancel_goes_through_the_same_frame(self):
    # Radar spoof keeps stock ACC alive for DAS_4 lead distance, so leftover stock ACC is not cancelled.
    from opendbc.car.chrysler.ram_hd_radar_spoof import RADAR_SPOOF_ENABLED
    if RADAR_SPOOF_ENABLED:
      self.skipTest("radar spoof leaves stock ACC engaged")
    CI = self._hd_long()
    CI.CS.stock_acc_active = True
    counter = 0
    for cycle in range(40):
      real = []
      if cycle % 2 == 0:
        counter = (counter + 1) % 16
        real = [self._real_frame(0, counter)]
      CI.update([(0, real)] if real else [])
      CI.CS.stock_acc_active = True
      _, sends = CI.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 0)
      out = [msg for msg in sends if msg[0] == 0x23A]
      if not real:
        self.assertEqual(out, [])  # never a second, standalone frame between the real ones
        continue
      self.assertEqual(len(out), 1)
      self.assertEqual(out[0][1][0], 0x01)
      self.assertEqual(out[0][1][1] >> 4, counter)
    # and it stops with the stock ACC
    CI.CS.stock_acc_active = False
    counter = (counter + 1) % 16
    CI.update([(0, [self._real_frame(0, counter)])])
    CI.CS.stock_acc_active = False
    _, sends = CI.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 0)
    out = [msg for msg in sends if msg[0] == 0x23A]
    self.assertEqual(out[0][1][0], 0x00)

  def test_cancel_request_from_openpilot_goes_through_the_same_frame(self):
    CI = self._hd_long()
    self._cycle(CI, [self._real_frame(0, 1)])
    CC = structs.CarControl()
    CC.cruiseControl.cancel = True
    out = self._cycle(CI, [self._real_frame(0, 2)], CC)
    self.assertEqual(len(out), 1)
    self.assertEqual(out[0][1][0], 0x01)
    self.assertEqual(out[0][1][1] >> 4, 2)

  def test_alt_buttons_address(self):
    # An empty fingerprint selects the alt buttons message (0x23B).
    CI = self._hd_long(gen_empty_fingerprint())
    self.assertEqual(CI.CS.cruise_btns, "CRUISE_BUTTONS_ALT")
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    frame = lambda c, b: packer.make_can_msg("CRUISE_BUTTONS_ALT", 0, {"ACC_Accel": b, "COUNTER": c})  # noqa: E731
    CI.update([(0, [frame(1, 0)])])
    CI.update([(0, [frame(2, 1)])])
    _, sends = CI.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 0)
    out = [msg for msg in sends if msg[0] == 0x23B]
    self.assertEqual(len(out), 1)
    self.assertEqual((out[0][2], out[0][1][0], out[0][1][1] >> 4), (2, 0, 2))

  def test_nothing_sent_without_real_frames(self):
    CI = self._hd_long()
    for _ in range(50):
      self.assertEqual(self._cycle(CI, []), [])

  def test_other_configurations_are_unchanged(self):
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    # Ram HD with stock longitudinal: no copies, no cancel, nothing sent for the buttons at all.
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=False)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    for counter in range(1, 20):
      CI.update([(0, [packer.make_can_msg(CI.CS.cruise_btns, 0, {"ACC_Accel": 1, "COUNTER": counter % 16})])])
      _, sends = CI.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 0)
      self.assertFalse(any(msg[0] in (0x23A, 0x23B) for msg in sends))
    # Ram 1500 and Pacifica keep their own paths.
    for candidate in (CAR.RAM_1500_5TH_GEN, CAR.CHRYSLER_PACIFICA_2018):
      CP, CP_SP = _params(candidate, alpha_long=True)
      CI = CarInterface(CP, CP_SP)
      CI.update([])
      p = CANPacker(DBC[candidate][Bus.pt])
      for counter in range(1, 20):
        CI.update([(0, [p.make_can_msg("CRUISE_BUTTONS", 0, {"ACC_Accel": 1, "COUNTER": counter % 16})])])
        _, sends = CI.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 0)
        self.assertFalse(any(msg[2] == 2 and len(msg[1]) == 3 and msg[1][0] == 0 for msg in sends), candidate)


class TestChryslerCreepGovernor(unittest.TestCase):
  """Ram HD creep governor (CREEP_GOV_* and LEAD_LAUNCH_* in values.py)."""
  STEP = CarControllerParams.CREEP_GOV_RATE * 0.02 + 0.006  # per DAS_3 frame (50 Hz), plus one raw step

  def _ci(self, candidate=CAR.RAM_HD_5TH_GEN, vego=0.0):
    CP, CP_SP = _params(candidate, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CI.CS.out.vEgo = vego
    CC = structs.CarControl()
    CC.enabled = True
    CC.longActive = True
    CC.actuators.longControlState = LongCtrlState.stopping
    CC.actuators.accel = -0.5
    return CI, CC

  def _lead(self, status=True, a_lead=0.0, d_rel=8.0):
    self.cc_sp = structs.CarControlSP()
    self.cc_sp.leadOne.status = status
    self.cc_sp.leadOne.aLeadK = a_lead
    self.cc_sp.leadOne.dRel = d_rel
    return self.cc_sp

  def _frames(self, CI, CC, n_apply):
    """Run n_apply frames; (DECEL_REQ, ACC_DECEL m/s^2, torque Nm) per DAS_3 sent. Checks the panda brake rules."""
    out = []
    for _ in range(n_apply):
      _, sends = CI.apply(CC.as_reader(), self.cc_sp, 0)
      for addr, dat, _bus in sends:
        if addr == 0x1F4:
          raw_decel = ((dat[2] & 0x0F) << 8) | dat[3]
          raw_trq = ((dat[0] & 0x1F) << 8) | dat[1]
          f = ((dat[4] >> 4) & 0x7, raw_decel * 0.004885 - 16.0, raw_trq * 0.25 - 500.0)
          if f[0]:
            # panda: never positive torque with ACC_DECEL active; ACC_DECEL within 2559..3275 (-3.5..0)
            self.assertLessEqual(f[2], 0.0)
            self.assertTrue(2559 <= raw_decel <= 3275, raw_decel)
          else:
            self.assertEqual(raw_decel, 4093)
          out.append(f)
    return out

  def _held(self, candidate=CAR.RAM_HD_5TH_GEN, lead=True, a_lead=0.0, d_rel=8.0):
    """Stopped and holding at -1.2 behind a lead, LongControl back to pid with no go request yet."""
    self._lead(lead, a_lead, d_rel)
    CI, CC = self._ci(candidate)
    CI.CS.out.standstill = True
    self._frames(CI, CC, 300)
    self.assertTrue(CI.CC.stop_hold)
    CC.actuators.longControlState = LongCtrlState.pid
    CC.actuators.accel = 0.0
    self._frames(CI, CC, 2)
    return CI, CC

  def _governing(self, d_gain=1.0, v=0.0, accel=0.12, n=100):
    """Governor running with the lead d_gain m further away than at the stop, rolling at v."""
    CI, CC = self._held()
    CC.actuators.accel = accel
    self._frames(CI, CC, 1)  # drive-off from standstill
    self.cc_sp.leadOne.dRel = 8.0 + d_gain
    CI.CS.out.vEgo = v
    CI.CS.out.standstill = v == 0.0
    self._frames(CI, CC, n)
    self.assertTrue(CI.CC.gov)
    return CI, CC

  def _assert_released_like_today(self, seq):
    self.assertEqual({f[0] for f in seq}, {0})
    base0 = torque_base(0.0)
    self.assertEqual([f[2] for f in seq][:2], [base0 + 5.0, base0 + 10.0])

  def test_constants(self):
    p = CarControllerParams
    self.assertEqual((p.CREEP_GOV_START_DECEL, p.CREEP_GOV_RATE, p.CREEP_GOV_K, p.CREEP_GOV_SLOPE), (-0.3, 0.55, 1.0, 0.3))
    self.assertAlmostEqual(p.CREEP_GOV_VMIN * 2.23694, 0.5, delta=0.01)
    self.assertAlmostEqual(p.CREEP_GOV_VMAX * 2.23694, 1.7, delta=0.01)
    self.assertEqual((p.CREEP_GOV_REF_TIME, p.CREEP_GOV_GAP_TAU, p.CREEP_GOV_STILL_TIME, p.CREEP_GOV_NEAR_ZERO), (2.0, 0.4, 0.5, -0.02))
    self.assertAlmostEqual(p.CREEP_GOV_REAPPLY_SPEED * 2.23694, 0.7, delta=0.01)
    self.assertEqual((p.LEAD_LAUNCH_ACCEL, p.LEAD_LAUNCH_TIME, p.CREEP_GOV_BRAKE_MARGIN), (0.25, 0.1, 0.3))
    self.assertEqual(p.STOP_HOLD_DECEL, -1.2)

  def test_hold_is_unchanged_until_drive_off(self):
    CI, CC = self._held()
    seq = self._frames(CI, CC, 50)
    self.assertTrue(all(f[0] == 1 and abs(f[1] - CarControllerParams.STOP_HOLD_DECEL) < 0.005 for f in seq))
    self.assertFalse(CI.CC.gov)

  def test_drive_off_steps_to_minus_0_3_then_ramps_to_0_with_brake_on(self):
    p = CarControllerParams
    CI, CC = self._held()
    CC.actuators.accel = 0.12
    seq = self._frames(CI, CC, 54)  # 0.54 s: still ramping, before the 0.5 s no-motion fallback can fire
    self.assertTrue(CI.CC.gov)
    self.assertFalse(CI.CC.stop_hold)
    d = [f[1] for f in seq]
    self.assertAlmostEqual(d[0], p.CREEP_GOV_START_DECEL, delta=0.015)
    self.assertTrue(all(f[0] == 1 and f[2] == p.BRAKE_TORQUE for f in seq))
    self.assertTrue(all(0.0 <= b - a <= self.STEP for a, b in zip(d, d[1:], strict=False)))
    # 0.3 / 0.55 = 0.55 s to ~0
    self.assertAlmostEqual(d[-1], -0.3 + 0.55 * 0.54, delta=0.015)

  def test_ride_law_k_times_cap_error_clipped(self):
    p = CarControllerParams
    # (gap gained m, vEgo m/s) -> clip(K * (v_cap - v), -1.2, 0), v_cap = clip(0.3 * gain, 0.224, 0.76)
    for gain, v in ((1.0, 0.5), (2.0, 0.4), (4.0, 1.0), (-1.0, 0.5), (0.0, 1.4), (0.0, 2.0), (2.0, 0.3)):
      with self.subTest(gain=gain, v=v):
        CI, CC = self._governing(gain, v, n=400)
        cap = min(max(0.3 * gain, p.CREEP_GOV_VMIN), p.CREEP_GOV_VMAX)
        want = min(max(1.0 * (cap - v), -1.2), 0.0)
        seq = self._frames(CI, CC, 10)
        if want < -0.005:
          self.assertEqual({f[0] for f in seq}, {1})
          self.assertAlmostEqual(seq[-1][1], want, delta=0.006)
        self.assertTrue(all(f[2] <= 0.0 for f in seq if f[0]))

  def test_ride_is_rate_limited_both_ways(self):
    CI, CC = self._governing(1.0, 0.25, n=200)  # cap 0.3: ~0 request
    CI.CS.out.vEgo = 1.5  # far over the cap: target -1.2
    d = [f[1] for f in self._frames(CI, CC, 300)]
    self.assertTrue(all(abs(b - a) <= self.STEP for a, b in zip(d, d[1:], strict=False)))
    self.assertAlmostEqual(d[-1], -1.2, delta=0.006)
    n = next(i for i, x in enumerate(d) if x <= -1.19)
    self.assertAlmostEqual(n * 0.02, 1.2 / 0.55, delta=0.1)
    CI.CS.out.vEgo = 0.25  # back under the cap: eases off at the same rate, never a drop
    d = [f[1] for f in self._frames(CI, CC, 50)]
    self.assertTrue(all(0.0 <= b - a <= self.STEP for a, b in zip(d, d[1:], strict=False)))

  def test_reference_gap_is_the_mean_of_the_last_2_s_of_the_hold(self):
    CI, CC = self._held(d_rel=12.0)
    self._frames(CI, CC, 300)
    self.cc_sp.leadOne.dRel = 8.0
    self._frames(CI, CC, 100)  # last 1 s at 8, the 1 s before at 12
    CC.actuators.accel = 0.12
    self._frames(CI, CC, 1)
    self.assertTrue(CI.CC.gov)
    self.assertAlmostEqual(CI.CC.gov_ref, 10.0, delta=0.05)

  def test_gap_is_low_passed_with_0_4_s(self):
    CI, CC = self._governing(0.0, 0.0, n=1)
    self.cc_sp.leadOne.dRel = 9.0
    self._frames(CI, CC, 40)
    self.assertAlmostEqual(CI.CC.gap_filt, 8.0 + (1 - np.exp(-1.0)), delta=0.02)

  def test_cap_floor_and_max(self):
    p = CarControllerParams
    CI, CC = self._governing(-3.0, 0.0, n=1)
    self.assertAlmostEqual(CI.CC._gov_cap()[1], p.CREEP_GOV_VMIN)
    self.cc_sp.leadOne.dRel = 8.0 + 5.0
    self._frames(CI, CC, 300)
    self.assertTrue(CI.CC.gov)
    self.assertAlmostEqual(CI.CC._gov_cap()[1], p.CREEP_GOV_VMAX)

  def test_fallback_releases_when_the_truck_does_not_move(self):
    p = CarControllerParams
    CI, CC = self._held()
    CC.actuators.accel = 0.12
    seq = self._frames(CI, CC, 200)
    on = [f[0] for f in seq]
    k_off = on.index(0)
    k_zero = next(i for i, f in enumerate(seq) if f[1] >= p.CREEP_GOV_NEAR_ZERO)
    self.assertAlmostEqual((k_off - k_zero) * 0.02, p.CREEP_GOV_STILL_TIME, delta=0.03)
    self.assertEqual(set(on[k_off:]), {0})
    self.assertTrue(CI.CC.gov and CI.CC.gov_released)
    # released like the normal release: torque restarts at base(0) and rises 5 Nm per frame
    base0 = torque_base(0.0)
    self.assertEqual([f[2] for f in seq[k_off:k_off + 2]], [base0 + 5.0, base0 + 10.0])
    # motion resets the timer: rolling at 0.1 m/s with a ~0 request does not release
    CI, CC = self._held()
    CC.actuators.accel = 0.12
    CI.CS.out.vEgo = 0.1
    self.assertEqual({f[0] for f in self._frames(CI, CC, 200)}, {1})
    # the timer restarts after motion: 0.3 s still, 0.2 s rolling, 0.3 s still again -> no release
    CI, CC = self._held()
    CC.actuators.accel = 0.12
    self._run_until_near_zero(CI, CC)
    seq = self._frames(CI, CC, 30)
    CI.CS.out.vEgo = 0.1
    seq += self._frames(CI, CC, 20)
    CI.CS.out.vEgo = 0.0
    seq += self._frames(CI, CC, 30)
    self.assertEqual({f[0] for f in seq}, {1})
    self.assertEqual(self._frames(CI, CC, 30)[-1][0], 0)  # 0.6 s still: released

  def _run_until_near_zero(self, CI, CC):
    for _ in range(200):
      if self._frames(CI, CC, 1) and CI.CC.accel >= CarControllerParams.CREEP_GOV_NEAR_ZERO:
        return
    self.fail("never reached ~0")

  def test_fallback_reapplies_at_0_7_mph_near_the_cap(self):
    p = CarControllerParams
    CI, CC = self._held()
    CC.actuators.accel = 0.12
    self.cc_sp.leadOne.dRel = 9.0  # cap 0.3 m/s
    self._frames(CI, CC, 200)
    self.assertTrue(CI.CC.gov_released)
    CI.CS.out.vEgo = 0.2
    self.assertEqual({f[0] for f in self._frames(CI, CC, 20)}, {0})
    CI.CS.out.vEgo = p.CREEP_GOV_REAPPLY_SPEED + 0.01
    seq = self._frames(CI, CC, 40)
    self.assertEqual({f[0] for f in seq}, {1})
    self.assertTrue(all(f[2] == p.BRAKE_TORQUE for f in seq))
    self.assertGreater(seq[0][1], -0.02)  # from ~0, rate-limited, no step
    # under the cap by more than CREEP_GOV_RELEASE_MARGIN with the request back at ~0: released again
    CI.CS.out.vEgo = 0.1
    seq = self._frames(CI, CC, 60)
    self.assertEqual(seq[-1][0], 0)
    # the cap gates the re-apply: at 0.7 mph with a 1.7 mph cap the request stays off
    CI, CC = self._held()
    CC.actuators.accel = 0.12
    self.cc_sp.leadOne.dRel = 13.0
    self._frames(CI, CC, 200)
    CI.CS.out.vEgo = p.CREEP_GOV_REAPPLY_SPEED + 0.01
    self.assertEqual({f[0] for f in self._frames(CI, CC, 20)}, {0})

  def test_restop_eases_back_to_the_hold_over_about_2_s(self):
    p = CarControllerParams
    CI, CC = self._governing(1.0, 0.3, n=200)
    CC.actuators.longControlState = LongCtrlState.stopping
    CC.actuators.accel = -0.1
    seq = self._frames(CI, CC, 2)
    self.assertFalse(CI.CC.gov)
    self.assertAlmostEqual(seq[-1][1], p.LOW_SPEED_BRAKE_DECEL, delta=0.006)  # stopping applies at once (as before)
    CI.CS.out.vEgo = 0.0
    seq = self._frames(CI, CC, 300)
    self.assertTrue(CI.CC.stop_hold)
    d = [f[1] for f in seq]
    n = next(i for i, x in enumerate(d) if x <= p.STOP_HOLD_DECEL + 0.005)
    self.assertTrue(1.6 <= n * 0.02 <= 2.1, n)
    self.assertTrue(all(abs(b - a) <= p.STOP_HOLD_JERK * 0.02 + 0.006 for a, b in zip(d, d[1:], strict=False)))

  def test_lead_launch_at_drive_off_releases_like_today(self):
    for a_lead in (0.25, 0.47):
      CI, CC = self._held(a_lead=a_lead)
      CC.actuators.accel = 0.12
      seq = self._frames(CI, CC, 8)
      self.assertFalse(CI.CC.gov)
      self._assert_released_like_today(seq)

  def test_lead_launch_while_governing_exits_after_0_1_s(self):
    CI, CC = self._governing(0.5, 0.3, n=200)
    self.cc_sp.leadOne.aLeadK = 0.3
    on = [f[0] for f in self._frames(CI, CC, 20)]
    self.assertEqual(on[:4], [1, 1, 1, 1])
    self.assertEqual(set(on[6:]), {0})
    self.assertFalse(CI.CC.gov)
    # short lead accel spikes (< 0.1 s) do not count
    CI, CC = self._governing(0.5, 0.3, n=200)
    for k in range(200):
      self.cc_sp.leadOne.aLeadK = 0.6 if k % 30 < 5 else 0.0
      self._frames(CI, CC, 1)
    self.assertTrue(CI.CC.gov)

  def test_no_lead_or_not_ram_hd_releases_like_today(self):
    CI, CC = self._held(lead=False)
    CC.actuators.accel = 0.12
    seq = self._frames(CI, CC, 8)
    self.assertFalse(CI.CC.gov)
    self._assert_released_like_today(seq)
    CI, CC = self._held(candidate=CAR.RAM_1500_5TH_GEN)
    CC.actuators.accel = 0.12
    self._frames(CI, CC, 8)
    self.assertFalse(CI.CC.gov)
    self.assertFalse(CI.CC.brake_mode)

  def test_lead_dropout_shorter_than_0_5_s_keeps_governing(self):
    CI, CC = self._governing(1.0, 0.5, n=200)
    self.cc_sp.leadOne.status = False
    self._frames(CI, CC, 40)
    self.assertTrue(CI.CC.gov)
    self._frames(CI, CC, 12)
    self.assertFalse(CI.CC.gov)
    self.assertFalse(CI.CC.brake_mode)
    # released as from the hold even with a small request (+0.05 is under the +0.1 drive-off threshold)
    CI, CC = self._governing(1.0, 0.5, n=200)
    CC.actuators.accel = 0.05
    self.cc_sp.leadOne.status = False
    self._frames(CI, CC, 52)
    self.assertEqual({f[0] for f in self._frames(CI, CC, 20)}, {0})

  def test_lead_far_away_releases(self):
    # uncapped cap reaches 5 mph (2.24 m/s) at ~7.5 m gained: normal release
    CI, CC = self._governing(7.0, 0.7, n=300)
    self.cc_sp.leadOne.dRel = 8.0 + 8.0
    self._frames(CI, CC, 100)
    self.assertFalse(CI.CC.gov)
    self.assertEqual({f[0] for f in self._frames(CI, CC, 10)}, {0})

  def test_exits_on_speed_disengage_brake_gas_and_cancel(self):
    p = CarControllerParams

    def setters():
      yield "speed", lambda CI, CC: setattr(CI.CS.out, "vEgo", p.LOW_SPEED_BRAKE_SPEED + 0.1)
      yield "disengage", lambda CI, CC: setattr(CC, "longActive", False)
      yield "brake", lambda CI, CC: setattr(CI.CS.out, "brakePressed", True)
      yield "gas", lambda CI, CC: setattr(CI.CS.out, "gasPressed", True)
      yield "cancel", lambda CI, CC: (setattr(CC, "enabled", False), setattr(CC, "longActive", False))

    for name, change in setters():
      with self.subTest(name):
        CI, CC = self._governing(1.0, 0.5, n=200)
        change(CI, CC)
        self._frames(CI, CC, 4)
        self.assertFalse(CI.CC.gov)
        self.assertFalse(CI.CC.gov_released)
        self.assertFalse(CI.CC.brake_mode and name != "speed")

  def test_real_braking_applies_at_once(self):
    p = CarControllerParams
    for accel in (-0.75, -1.5):  # at or below BRAKE_ENTER_ACCEL
      CI, CC = self._governing(1.0, 0.3, n=200)
      CC.actuators.accel = accel
      self.assertAlmostEqual(self._frames(CI, CC, 2)[-1][1], accel, delta=0.006)
    # deeper than the governor's request by more than 0.3 (request ~0 here)
    CI, CC = self._governing(1.0, 0.3, n=200)
    CC.actuators.accel = -0.35
    self.assertAlmostEqual(self._frames(CI, CC, 2)[-1][1], -0.35, delta=0.006)
    # within 0.3: rate-limited
    CI, CC = self._governing(1.0, 0.3, n=200)
    CC.actuators.accel = -0.25
    d = [f[1] for f in self._frames(CI, CC, 20)]
    self.assertGreater(d[0], -0.03)
    self.assertTrue(all(abs(b - a) <= self.STEP for a, b in zip(d, d[1:], strict=False)))
    # while released by the fallback, a real brake request re-applies at once
    CI, CC = self._held()
    CC.actuators.accel = 0.12
    self._frames(CI, CC, 200)
    self.assertTrue(CI.CC.gov_released)
    CC.actuators.accel = -0.8
    seq = self._frames(CI, CC, 2)
    self.assertEqual(seq[-1][0], 1)
    self.assertAlmostEqual(seq[-1][1], -0.8, delta=0.006)
    self.assertEqual(seq[-1][2], p.BRAKE_TORQUE)

  def test_torque_never_positive_with_the_brake_request_in_a_creep_sequence(self):
    # stop, creep behind a slow lead with jittery speed and lead data, re-stop, creep again (panda rules
    # are checked on every frame in _frames)
    CI, CC = self._held()
    rng = np.random.default_rng(0)
    CC.actuators.accel = 0.15
    gap, v = 8.0, 0.0
    for k in range(3000):
      lead_v = 0.6 if k < 1500 else 0.2
      gap += (lead_v - v) * 0.01
      v = max(0.0, v + (0.5 + (CI.CC.accel if CI.CC.brake_mode else 0.0)) * 0.01)
      CI.CS.out.vEgo = float(v + rng.normal(0, 0.02)) if v > 0.05 else v
      self.cc_sp.leadOne.dRel = float(gap + rng.normal(0, 0.1))
      self.cc_sp.leadOne.aLeadK = float(rng.normal(0, 0.05))
      seq = self._frames(CI, CC, 1)
      for f in seq:
        self.assertGreaterEqual(f[1], -3.5)
    self.assertLess(v, 1.2)  # the governor kept the toy plant near the cap


class TestChryslerDas4Icon(unittest.TestCase):
  """Ram HD DAS_4 (0x1F5) cluster ACC icon: byte 5 low nibble 1 off / 2+i ready / 8+i engaged, i from the personality."""
  BARS_TO_I = {1: 0, 2: 1, 3: 3}  # aggressive 1 bar, standard 2 bars, relaxed 4 bars

  def _pack(self, *args, **kwargs):
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    addr, dat, bus = chryslercan.create_das_4(packer, *args, **kwargs)
    self.assertEqual((addr, bus), (0x1F5, 0))
    return dat

  def test_create_das_4_states_and_personalities(self):
    for bars, i in self.BARS_TO_I.items():
      for engaged, ready, acc_state, nibble in ((True, True, 4, 8 + i), (False, True, 3, 2 + i), (False, False, 0, 1)):
        with self.subTest(bars=bars, engaged=engaged, ready=ready):
          icon = chryslercan.das_4_icon(engaged, ready, bars)
          self.assertEqual(icon, nibble)
          dat = self._pack(acc_state, 89 / 3.6, icon)
          self.assertEqual(dat[5], 0x80 | nibble)  # FCW_BRAKE_DISABLED (0x80) + icon
          self.assertEqual(dat[7], 0xFE)  # no lead distance, as the DASM sends it
          self.assertEqual(dat[4], acc_state << 4)
          self.assertEqual((dat[0], dat[3], dat[6]), (0, 0, 0))
          self.assertEqual((dat[1], dat[2]), (89, 55))
    # three bars (i = 2: nibbles 4 ready, 10 engaged) is never produced
    produced = {chryslercan.das_4_icon(e, r, b) for e in (True, False) for r in (True, False) for b in range(6)}
    self.assertEqual(produced, {1, 2, 3, 5, 8, 9, 11})

  def test_bars_out_of_range_are_clipped(self):
    self.assertEqual(chryslercan.das_4_icon(True, True, 0), 8)   # unset -> 1 bar
    self.assertEqual(chryslercan.das_4_icon(True, True, 4), 11)  # -> 4 bars
    self.assertEqual(chryslercan.das_4_icon(False, True, 7), 5)

  def test_without_icon_the_frame_is_unchanged(self):
    dat = self._pack(4, 89 / 3.6)
    self.assertEqual(dat[5], 0x80)
    self.assertEqual(dat[7], 0x00)

  def _das4_from_controller(self, candidate, setup, n=20):
    CP, CP_SP = _params(candidate, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CI.CS.out.vEgo = 10.0
    CC = structs.CarControl()
    CC.actuators.longControlState = LongCtrlState.pid
    CC.hudControl.setSpeed = 89 / 3.6
    setup(CI, CC)
    frames = []
    for _ in range(n):
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      frames += [bytes(d) for a, d, b in sends if a in (0x1F5, 0xE8) and b == 0]
    self.assertTrue(frames)
    return frames[-1]

  def test_controller_sends_the_icon_on_ram_hd_long(self):
    def engaged(CI, CC):
      CC.enabled = CC.longActive = True

    def enabled_not_long(CI, CC):
      CC.enabled = True

    def main_on_only(CI, CC):
      CI.CS.stock_acc_available = True

    def off(CI, CC):
      pass

    for bars, i in self.BARS_TO_I.items():
      for setup, nibble, acc_state in ((engaged, 8 + i, 4), (enabled_not_long, 2 + i, 3), (main_on_only, 2 + i, 3), (off, 1, 0)):
        with self.subTest(bars=bars, state=setup.__name__):
          def s(CI, CC, setup=setup, bars=bars):
            setup(CI, CC)
            CC.hudControl.leadDistanceBars = bars
          dat = self._das4_from_controller(CAR.RAM_HD_5TH_GEN, s)
          self.assertEqual(dat[5], 0x80 | nibble)
          self.assertEqual(dat[4], acc_state << 4)
          self.assertEqual(dat[7], 0xFE)

  def test_other_cars_unchanged(self):
    # Ram 1500 openpilot long: byte 5 stays 0x80, byte 7 0, ACC_STATE 3 only when enabled (as before).
    def main_on_only(CI, CC):
      CI.CS.stock_acc_available = True
      CC.hudControl.leadDistanceBars = 3
    dat = self._das4_from_controller(CAR.RAM_1500_5TH_GEN, main_on_only)
    self.assertEqual((dat[4], dat[5], dat[7]), (0x00, 0x80, 0x00))

    def engaged(CI, CC):
      CC.enabled = CC.longActive = True
      CC.hudControl.leadDistanceBars = 3
    dat = self._das4_from_controller(CAR.RAM_1500_5TH_GEN, engaged)
    self.assertEqual((dat[4], dat[5], dat[7]), (0x40, 0x80, 0x00))
    # stock longitudinal Ram HD: no DAS_4 at all
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN, alpha_long=False)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CC = structs.CarControl()
    CC.enabled = True
    for _ in range(20):
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      self.assertFalse(any(a == 0x1F5 for a, _, _ in sends))


class TestChryslerRamHdLaneKeepIcon(unittest.TestCase):
  """Ram HD DAS_6 (0x275) lane-keep icon, as the DASM sends it for its own LaneSense (Dec 1 capture)."""
  FRAMES = {
    "off": "0001000083000001",
    "white": "0004000087000100",
    "green": "0003000087000200",
    "orange_left": "0009000087000300",
    "orange_right": "000a000087000300",
  }
  VA = structs.CarControl.HUDControl.VisualAlert

  def _pack(self, candidate, state, auto_high_beam=0, hud_alert=None, lkas_active=True, car_model=1):
    CP, _ = _params(candidate, alpha_long=True)
    packer = CANPacker(DBC[candidate][Bus.pt])
    mads = MadsDataSP(False, False, False)
    addr, dat, bus = chryslercan.create_lkas_hud(packer, CP, lkas_active, hud_alert or self.VA.none, 10, car_model,
                                                 auto_high_beam, mads, state)
    return addr, bytes(dat), bus

  def test_create_lkas_hud_ram_hd_states(self):
    for state, frame in self.FRAMES.items():
      with self.subTest(state=state):
        addr, dat, bus = self._pack(CAR.RAM_HD_5TH_GEN, state)
        self.assertEqual((addr, bus), (0x275, 0))
        self.assertEqual(dat.hex(), frame)
        # the camera's byte 1 (car_model) is not copied on the HD, the steer-required alert does not change the
        # frame, and auto high beam (bit 47) still passes through
        self.assertEqual(self._pack(CAR.RAM_HD_5TH_GEN, state, car_model=0x0E)[1].hex(), frame)
        self.assertEqual(self._pack(CAR.RAM_HD_5TH_GEN, state, hud_alert=self.VA.steerRequired)[1].hex(), frame)
        self.assertEqual(self._pack(CAR.RAM_HD_5TH_GEN, state, auto_high_beam=1)[1][5], 0x80)

  def test_state_logic(self):
    f = chryslercan.ram_hd_lkas_hud_state
    self.assertEqual(f(True, True, False, False), "green")
    self.assertEqual(f(True, False, False, False), "green")
    self.assertEqual(f(True, True, True, False), "orange_left")
    self.assertEqual(f(True, True, False, True), "orange_right")
    self.assertEqual(f(False, True, False, False), "white")
    self.assertEqual(f(False, True, True, True), "white")  # no orange unless steering
    self.assertEqual(f(False, False, False, False), "off")

  def _run(self, candidate, setup, n=400, step=None):
    """Run the controller n frames; return the last DAS_6 frame. step(CI, CC, i) can change inputs per frame."""
    CP, CP_SP = _params(candidate, alpha_long=True)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    CI.CS.out.vEgo = 25.0
    CC = structs.CarControl()
    CC_SP = structs.CarControlSP()
    setup(CI, CC, CC_SP)
    frames = []
    for i in range(n):
      if step is not None:
        step(CI, CC, i)
      _, sends = CI.apply(CC.as_reader(), CC_SP, 0)
      frames += [bytes(d).hex() for a, d, b in sends if a in (0x275, 0xFA, 0x2A6) and b == 0]
    self.assertTrue(frames)
    return frames, CI

  def _steering(self, CI, CC, CC_SP):
    CI.CS.out.cruiseState.available = True
    CC.enabled = CC.latActive = True
    CC.actuators.torque = 0.3

  def test_controller_states(self):
    def off(CI, CC, CC_SP):
      pass

    def main_on(CI, CC, CC_SP):  # ready to enable
      CI.CS.out.cruiseState.available = True

    def mads_paused(CI, CC, CC_SP):  # MADS on, lateral paused (brake / blinker)
      CI.CS.out.cruiseState.available = True
      CC_SP.mads.available = CC_SP.mads.enabled = True

    def below_steer_speed(CI, CC, CC_SP):
      self._steering(CI, CC, CC_SP)
      CI.CS.out.vEgo = 10.0  # minSteerSpeed is 16 m/s on the HD

    def lane_change(CI, CC, CC_SP):
      self._steering(CI, CC, CC_SP)
      CI.CS.out.leftBlinker = True
      CC.actuators.torque = 0.8

    def mads_steering(CI, CC, CC_SP):
      CI.CS.out.cruiseState.available = True
      CC_SP.mads.available = CC_SP.mads.enabled = True
      CC.latActive = True
      CC.actuators.torque = -0.5

    def steer_required(CI, CC, CC_SP):
      self._steering(CI, CC, CC_SP)
      CC.hudControl.visualAlert = self.VA.steerRequired

    for setup, state in ((off, "off"), (main_on, "white"), (mads_paused, "white"), (below_steer_speed, "white"),
                         (self._steering, "green"), (lane_change, "green"), (mads_steering, "green"), (steer_required, "green")):
      with self.subTest(state=setup.__name__):
        frames, _ = self._run(CAR.RAM_HD_5TH_GEN, setup)
        self.assertEqual(frames[-1], self.FRAMES[state])
    # after a stop of steering (EPS lockout first 2 s), the icon is white until the control bit comes on
    frames, _ = self._run(CAR.RAM_HD_5TH_GEN, self._steering, n=150)
    self.assertEqual(set(frames), {self.FRAMES["white"]})

  def _saturated(self, torque, hold, after=None, n=None, eps_follows=True, **kw):
    def step(CI, CC, i):
      if eps_follows:  # the EPS motor torque follows what we send (otherwise the measured-torque limit holds it back)
        CI.CS.out.steeringTorqueEps = CI.CC.apply_torque_last
      if i >= 300:
        CC.actuators.torque = torque if i < 300 + hold else (after if after is not None else torque)
      for k, v in kw.items():
        setattr(CI.CS.out, k, v)
    n = n or 300 + hold + (60 if after is not None else 0)
    return self._run(CAR.RAM_HD_5TH_GEN, self._steering, n=n, step=step)

  def test_orange_when_saturated_on_the_side_it_drifts_to(self):
    # saturated left (positive) request: drifting right
    frames, CI = self._saturated(1.0, 100)
    self.assertEqual(frames[-1], self.FRAMES["orange_right"])
    frames, CI = self._saturated(-1.0, 150)  # longer ramp from +0.3 to -1
    self.assertEqual(frames[-1], self.FRAMES["orange_left"])

  def test_orange_needs_the_saturation_timer(self):
    # the torque ramps up 14 per 50 Hz frame from 0.3*361 to 361 (~0.36 s), then the 0.4 s timer must fill
    frames, _ = self._saturated(1.0, 50)
    self.assertEqual(frames[-1], self.FRAMES["green"])

  def test_orange_clears_back_to_green(self):
    frames, _ = self._saturated(1.0, 100, after=0.5)
    self.assertIn(self.FRAMES["orange_right"], frames)
    self.assertEqual(frames[-1], self.FRAMES["green"])

  def test_no_orange_while_the_torque_limits_hold_the_command_back(self):
    frames, _ = self._saturated(1.0, 100, eps_follows=False)
    self.assertEqual(frames[-1], self.FRAMES["green"])

  def test_no_orange_with_driver_torque_or_at_low_speed(self):
    frames, _ = self._saturated(1.0, 100, steeringPressed=True)
    self.assertNotIn(self.FRAMES["orange_right"], frames)
    frames, _ = self._saturated(1.0, 100, vEgo=9.0)  # below 10 m/s (and the steering speed): white
    self.assertEqual(frames[-1], self.FRAMES["white"])
    self.assertNotIn(self.FRAMES["orange_right"], frames)

  def test_other_cars_unchanged(self):
    # frames as before this change (byte 1 = 0 = the camera's CAR_MODEL in this harness)
    expected = {
      CAR.RAM_1500_5TH_GEN: {"off": "0100000000000000", "steering": "0100000000000000", "steer_required": "0000000600000000"},
      CAR.CHRYSLER_PACIFICA_2018: {"off": "0100000000000000", "steering": "0200030700000000", "steer_required": "0000000600000000"},
      CAR.JEEP_GRAND_CHEROKEE_2019: {"off": "0100000000000000", "steering": "0200030700000000", "steer_required": "0000000600000000"},
    }

    def steer_required(CI, CC, CC_SP):
      self._steering(CI, CC, CC_SP)
      CC.hudControl.visualAlert = self.VA.steerRequired

    for car, exp in expected.items():
      for name, setup in (("off", lambda CI, CC, CC_SP: None), ("steering", self._steering), ("steer_required", steer_required)):
        with self.subTest(car=car, state=name):
          frames, _ = self._run(car, setup)
          self.assertEqual(frames[-1], exp[name])

    # saturation on another car changes nothing
    def sat(CI, CC, i):
      if i >= 300:
        CC.actuators.torque = 1.0
    frames, _ = self._run(CAR.CHRYSLER_PACIFICA_2018, self._steering, n=450, step=sat)
    self.assertEqual(frames[-1], "0200030700000000")
