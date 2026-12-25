import os
import unittest
from types import SimpleNamespace

from opendbc.car.chrysler.ram_hd_blinker import (
  MAX_PULSES, PULSE2_DELAY_S, PULSE2_MIN_S, STALE_NS, RamHdAutoBlinker,
  blinker_payload, capture_steering_levers, frame_fresh, live_blinker_bits,
)


LIVE_65 = bytes([0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x65, 0x77])
LIVE_72 = bytes([0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x72, 0x77])
LIVE_62 = bytes([0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x62, 0x77])


class TestRamHdBlinkerPayload(unittest.TestCase):
  def test_preserves_bytes_1_to_7_including_drifting_byte6(self):
    for live in (LIVE_65, LIVE_72, LIVE_62):
      left = blinker_payload(live, "left")
      self.assertEqual(left[0] & 0x03, 0x01)
      self.assertEqual(left[0] & ~0x03, live[0] & ~0x03)
      self.assertEqual(left[1:], live[1:])
      self.assertEqual(left[6], live[6])

  def test_rejects_stale_missing_and_non_8_byte(self):
    now = 1_000_000_000
    self.assertFalse(frame_fresh(None, now, now))
    self.assertFalse(frame_fresh(b"\x04" * 7, now, now))
    self.assertFalse(frame_fresh(LIVE_65, now - STALE_NS - 1, now))
    self.assertTrue(frame_fresh(LIVE_65, now - STALE_NS, now))

  def test_capture_requires_bus0_8_bytes(self):
    packets = [(10, [(0x318, LIVE_72, 0), (0x318, b"\x00" * 7, 0), (0x318, LIVE_65, 2)])]
    dat, nanos = capture_steering_levers(packets)
    self.assertEqual(dat, LIVE_72)
    self.assertEqual(nanos, 10)

  def test_no_file_trigger_left_behind(self):
    self.assertFalse(os.path.exists("/tmp/ram_hd_blinker_test"))
    import opendbc.car.chrysler.ram_hd_blinker as mod
    self.assertFalse(hasattr(mod, "TRIGGER_PATH"))
    self.assertFalse(hasattr(mod, "consume_trigger"))


class TestRamHdTwoPulses(unittest.TestCase):
  def setUp(self):
    self.seq = RamHdAutoBlinker()
    self.now = 5_000_000_000

  def _pulse(self, request=True, live=LIVE_65, brake=False, dt_s=0.0):
    self.now += int(dt_s * 1e9)
    return self.seq.update(request, live, self.now, self.now, brake)

  def test_two_single_frames_spaced_after_first_cycle(self):
    first = self._pulse()
    self.assertEqual(len(first), 1)
    self.assertEqual(first[0][0], 0x318)
    self.assertEqual(first[0][2], 0)
    self.assertEqual(first[0][1][0] & 0x03, 0x01)
    self.assertEqual(first[0][1][6], 0x65)

    # No burst: subsequent frames before Pulse 2 are empty.
    for _ in range(10):
      self.assertEqual(self._pulse(dt_s=0.01), [])

    # Still too early at 2.04 s.
    early = self._pulse(dt_s=PULSE2_MIN_S - 0.01 - 0.10)
    self.assertEqual(early, [])

    # Pulse 2 at the configured delay.
    remaining = PULSE2_DELAY_S - PULSE2_MIN_S + 0.01
    second = self._pulse(dt_s=remaining)
    self.assertEqual(len(second), 1)
    self.assertEqual(second[0][1][6], 0x65)
    self.assertEqual(self.seq.pulses_sent, MAX_PULSES)

    # Never a third pulse.
    self.assertEqual(self._pulse(dt_s=1.0), [])

  def test_pulse2_suppressed_if_lane_change_cancels(self):
    self.assertEqual(len(self._pulse()), 1)
    self.assertEqual(self._pulse(request=False, dt_s=1.0), [])
    self.assertEqual(self._pulse(request=False, dt_s=1.2), [])
    self.assertEqual(self.seq.pulses_sent, 0)

  def test_pulse2_suppressed_if_driver_flips_stalk(self):
    self.assertEqual(len(self._pulse()), 1)
    stalk = bytes([0x05, 0x11, 0x22, 0x33, 0x44, 0x55, 0x65, 0x77])
    self.assertEqual(live_blinker_bits(stalk), 0x01)
    self.assertEqual(self._pulse(live=stalk, dt_s=PULSE2_DELAY_S), [])
    # Stalk ends the automatic sequence for this lane change.
    self.assertEqual(self.seq.pulses_sent, MAX_PULSES)

  def test_skips_when_live_stalk_bits_nonzero(self):
    stalk = bytes([0x06, 0x11, 0x22, 0x33, 0x44, 0x55, 0x72, 0x77])
    self.assertEqual(self._pulse(live=stalk), [])
    self.assertEqual(self.seq.pulses_sent, MAX_PULSES)

  def test_skips_stale_or_missing_frame(self):
    self.now = 5_000_000_000
    self.assertEqual(self.seq.update(True, None, 0, self.now, False), [])
    self.assertEqual(self.seq.update(True, LIVE_65, self.now - STALE_NS - 5, self.now, False), [])
    self.assertEqual(self.seq.update(True, b"\x04" * 7, self.now, self.now, False), [])

  def test_skips_on_brake(self):
    self.assertEqual(self._pulse(brake=True), [])

  def test_pulse2_uses_fresh_drifting_byte6(self):
    first = self._pulse(live=LIVE_72)
    self.assertEqual(first[0][1][6], 0x72)
    second = self._pulse(live=LIVE_62, dt_s=PULSE2_DELAY_S)
    self.assertEqual(len(second), 1)
    self.assertEqual(second[0][1][6], 0x62)
    self.assertEqual(second[0][1][1:6], LIVE_62[1:6])
    self.assertEqual(second[0][1][7], LIVE_62[7])


class TestRamHdCarControllerBlinker(unittest.TestCase):
  def _cs(self, now, live=LIVE_65, left=False, right=False, brake=False):
    return SimpleNamespace(
      steering_levers_dat=live,
      steering_levers_nanos=now,
      out=SimpleNamespace(leftBlinker=left, rightBlinker=right, brakePressed=brake),
    )

  def _cc(self, left=True, lat=True, long=True):
    return SimpleNamespace(leftBlinker=left, latActive=lat, longActive=long)

  def test_controller_sends_two_pulses_and_skips_manual_stalk(self):
    from opendbc.car.chrysler.carcontroller import CarController
    from opendbc.car.chrysler.values import CAR

    cc = CarController.__new__(CarController)
    cc.CP = SimpleNamespace(carFingerprint=CAR.RAM_HD_5TH_GEN)
    cc.ram_hd_auto_blinker = RamHdAutoBlinker()

    now = 9_000_000_000
    first = cc._ram_hd_auto_blinker(self._cc(), self._cs(now), now)
    self.assertEqual(len(first), 1)
    self.assertEqual(first[0][0], 0x318)
    self.assertEqual(len(first[0][1]), 8)
    self.assertEqual(first[0][1][6], 0x65)

    mid = cc._ram_hd_auto_blinker(self._cc(), self._cs(now + 100_000_000), now + 100_000_000)
    self.assertEqual(mid, [])

    later = now + int(PULSE2_DELAY_S * 1e9)
    second = cc._ram_hd_auto_blinker(self._cc(), self._cs(later, live=LIVE_62), later)
    self.assertEqual(len(second), 1)
    self.assertEqual(second[0][1][6], 0x62)

    # Manual stalk: no automatic TX.
    cc.ram_hd_auto_blinker.reset()
    stalk = cc._ram_hd_auto_blinker(self._cc(), self._cs(later, left=True), later)
    self.assertEqual(stalk, [])
    self.assertFalse(os.path.exists("/tmp/ram_hd_blinker_test"))

  def test_non_ram_hd_sends_nothing(self):
    from opendbc.car.chrysler.carcontroller import CarController
    from opendbc.car.chrysler.values import CAR

    cc = CarController.__new__(CarController)
    cc.CP = SimpleNamespace(carFingerprint=CAR.RAM_1500_5TH_GEN)
    cc.ram_hd_auto_blinker = RamHdAutoBlinker()
    now = 1_000_000_000
    self.assertEqual(cc._ram_hd_auto_blinker(self._cc(), self._cs(now), now), [])
