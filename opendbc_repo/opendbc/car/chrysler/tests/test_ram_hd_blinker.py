#!/usr/bin/env python3
import os
import tempfile
import unittest
from unittest import mock

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.chrysler import ram_hd_blinker_test as blinker
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.values import CAR

LKAS_COMMAND = 0x276
DAS_6 = 0x275
DAS_3 = 0x1F4
DAS_4 = 0x1F5
DAS_5 = 0x271
NOW = 10_000_000_000


def _params(candidate, alpha_long=True):
  fingerprint = gen_empty_fingerprint()
  CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=alpha_long, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], alpha_long=alpha_long, is_release_sp=False, docs=False)
  return CP, CP_SP


def _live(byte6, byte0=0x04):
  # Stock idle frames from the truck: 04 00 01 00 00 00 65/72 00
  return bytes([byte0, 0x00, 0x01, 0x00, 0x00, 0x00, byte6, 0x00])


class TestRamHdBlinkerPayload(unittest.TestCase):
  def test_preserves_bytes_1_7_and_flips_only_turn_bits(self):
    for byte6 in (0x65, 0x72):
      live = _live(byte6, byte0=0x04)
      left = blinker.blinker_payload(live, "left")
      right = blinker.blinker_payload(live, "right")
      self.assertEqual(left, bytes([0x05, 0x00, 0x01, 0x00, 0x00, 0x00, byte6, 0x00]))
      self.assertEqual(right, bytes([0x06, 0x00, 0x01, 0x00, 0x00, 0x00, byte6, 0x00]))
      self.assertEqual(left[1:], live[1:])
      self.assertEqual(right[1:], live[1:])
      self.assertEqual(left[0] & ~0x03, live[0] & ~0x03)
      self.assertEqual(right[0] & ~0x03, live[0] & ~0x03)

  def test_clears_existing_turn_bits_before_setting_one_side(self):
    live = _live(0x65, byte0=0x07)  # both bits already set, plus high beam bit 2
    self.assertEqual(blinker.blinker_payload(live, "left")[0], 0x05)
    self.assertEqual(blinker.blinker_payload(live, "right")[0], 0x06)


class TestRamHdBlinkerTriggerFile(unittest.TestCase):
  def setUp(self):
    fd, self.path = tempfile.mkstemp(prefix="ram_hd_blinker_test_")
    os.close(fd)
    os.remove(self.path)

  def tearDown(self):
    blinker.discard_trigger(self.path)

  def test_default_one_frame_and_consume_deletes(self):
    with open(self.path, "w", encoding="utf-8") as f:
      f.write("left\n")
    self.assertEqual(blinker.consume_trigger(self.path), ("left", 1))
    self.assertFalse(os.path.exists(self.path))
    self.assertIsNone(blinker.consume_trigger(self.path))

  def test_count_is_capped(self):
    with open(self.path, "w", encoding="utf-8") as f:
      f.write("right:99")
    self.assertEqual(blinker.consume_trigger(self.path), ("right", blinker.MAX_FRAMES))
    self.assertFalse(os.path.exists(self.path))

  def test_invalid_trigger_is_discarded(self):
    with open(self.path, "w", encoding="utf-8") as f:
      f.write("hazard")
    self.assertIsNone(blinker.consume_trigger(self.path))
    self.assertFalse(os.path.exists(self.path))


class TestRamHdBlinkerCarPort(unittest.TestCase):
  def setUp(self):
    fd, self.path = tempfile.mkstemp(prefix="ram_hd_blinker_test_")
    os.close(fd)
    os.remove(self.path)
    self.trigger_patch = mock.patch.object(blinker, "TRIGGER_PATH", self.path)
    self.trigger_patch.start()
    # carcontroller imported the helpers by name, so patch those bindings too
    self.cc_path_patch = mock.patch("opendbc.car.chrysler.carcontroller.consume_trigger",
                                    side_effect=lambda: blinker.consume_trigger(self.path))
    self.cc_discard_patch = mock.patch("opendbc.car.chrysler.carcontroller.discard_trigger",
                                       side_effect=lambda: blinker.discard_trigger(self.path))
    self.cc_path_patch.start()
    self.cc_discard_patch.start()

  def tearDown(self):
    self.cc_discard_patch.stop()
    self.cc_path_patch.stop()
    self.trigger_patch.stop()
    blinker.discard_trigger(self.path)

  def _ci(self, candidate=CAR.RAM_HD_5TH_GEN, live=None, nanos=NOW, standstill=True, v_ego=0.0,
          left=False, right=False):
    CP, CP_SP = _params(candidate)
    CI = CarInterface(CP, CP_SP)
    if live is not None:
      CI.update([(nanos, [(0x318, live, 0)])])
    else:
      CI.update([])
    CI.CS.out.standstill = standstill
    CI.CS.out.vEgo = v_ego
    CI.CS.out.leftBlinker = left
    CI.CS.out.rightBlinker = right
    CI.CS.lkas_car_model = 1
    return CI

  def _write(self, text):
    with open(self.path, "w", encoding="utf-8") as f:
      f.write(text)

  def _apply(self, CI, now=NOW):
    CC = structs.CarControl()
    return CI.apply(CC.as_reader(), structs.CarControlSP(), now)[1]

  def _ids(self, sends):
    return [(addr, dat, bus) for addr, dat, bus in sends]

  def test_left_one_frame_preserves_live_bytes_and_lkas_das(self):
    live = _live(0x65)
    baseline = self._apply(self._ci(live=live))
    CI = self._ci(live=live)
    self._write("left")
    sends = self._apply(CI)
    blinks = [msg for msg in sends if msg[0] == 0x318]
    self.assertEqual(blinks, [(0x318, blinker.blinker_payload(live, "left"), 0)])
    self.assertEqual(blinks[0][1][6], 0x65)
    self.assertEqual([m for m in sends if m[0] != 0x318], baseline)
    self.assertTrue(any(m[0] == LKAS_COMMAND for m in sends))
    self.assertTrue(any(m[0] == DAS_6 for m in sends))
    self.assertEqual([m for m in sends if m[0] in (LKAS_COMMAND, DAS_6, DAS_3, DAS_4, DAS_5)],
                     [m for m in baseline if m[0] in (LKAS_COMMAND, DAS_6, DAS_3, DAS_4, DAS_5)])
    self.assertFalse(os.path.exists(self.path))
    # one-shot: the next cycle sends no second 0x318
    again = self._apply(CI, NOW + 10_000_000)
    self.assertFalse(any(m[0] == 0x318 for m in again))

  def test_right_preserves_byte6_0x72(self):
    live = _live(0x72)
    CI = self._ci(live=live)
    self._write("right")
    sends = self._apply(CI)
    blinks = [msg for msg in sends if msg[0] == 0x318]
    self.assertEqual(len(blinks), 1)
    self.assertEqual(blinks[0][1], bytes([0x06, 0x00, 0x01, 0x00, 0x00, 0x00, 0x72, 0x00]))

  def test_bounded_count_sends_one_frame_per_cycle(self):
    CI = self._ci(live=_live(0x65))
    self._write("left:3")
    sent = []
    for i in range(5):
      sends = self._apply(CI, NOW + i * 10_000_000)
      sent.extend(msg for msg in sends if msg[0] == 0x318)
    self.assertEqual(len(sent), 3)

  def test_blocked_when_moving(self):
    baseline = self._apply(self._ci(live=_live(0x65), standstill=False, v_ego=1.2))
    CI = self._ci(live=_live(0x65), standstill=False, v_ego=1.2)
    self._write("left")
    sends = self._apply(CI)
    self.assertFalse(any(m[0] == 0x318 for m in sends))
    self.assertEqual(sends, baseline)
    self.assertFalse(os.path.exists(self.path))

  def test_blocked_when_blinker_already_active(self):
    CI = self._ci(live=_live(0x65), left=True)
    self._write("right")
    sends = self._apply(CI)
    self.assertFalse(any(m[0] == 0x318 for m in sends))

  def test_blocked_when_live_turn_bits_set(self):
    CI = self._ci(live=_live(0x65, byte0=0x05))
    self._write("left")
    sends = self._apply(CI)
    self.assertFalse(any(m[0] == 0x318 for m in sends))

  def test_blocked_when_missing_or_stale(self):
    CI = self._ci(live=None)
    self._write("left")
    self.assertFalse(any(m[0] == 0x318 for m in self._apply(CI)))

    CI = self._ci(live=_live(0x65), nanos=NOW)
    self._write("left")
    stale_now = NOW + blinker.STALE_NS + 1
    self.assertFalse(any(m[0] == 0x318 for m in self._apply(CI, stale_now)))

  def test_blocked_on_non_ram_hd(self):
    CI = self._ci(candidate=CAR.RAM_1500_5TH_GEN, live=_live(0x65))
    self._write("left")
    sends = self._apply(CI)
    self.assertFalse(any(m[0] == 0x318 for m in sends))
    self.assertFalse(os.path.exists(self.path))

  def test_raw_capture_ignores_other_buses_and_short_frames(self):
    CP, CP_SP = _params(CAR.RAM_HD_5TH_GEN)
    CI = CarInterface(CP, CP_SP)
    live = _live(0x65)
    CI.update([(NOW, [(0x318, live, 1), (0x318, live[:7], 0)])])
    self.assertIsNone(CI.CS.steering_levers_dat)
    CI.update([(NOW, [(0x318, live, 0)])])
    self.assertEqual(CI.CS.steering_levers_dat, live)
    self.assertEqual(CI.CS.steering_levers_nanos, NOW)


if __name__ == "__main__":
  unittest.main()
