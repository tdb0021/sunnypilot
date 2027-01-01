#!/usr/bin/env python3
import unittest
from collections import deque
from pathlib import Path

from opendbc.can.packer import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.chrysler.chryslercan import chrysler_checksum
from opendbc.car.chrysler.interface import CarInterface
from opendbc.car.chrysler.radar_interface import RadarInterface
from opendbc.car.chrysler.ram_hd_radar_spoof import (
  ECM_2_ADDR, ESP_1_ADDR, ESP_2_ADDR, ESP_8_ADDR, LEAD_BIAS_M, RADAR_SPOOF_ENABLED,
  SPOOF_GAS_OVERRIDE, TRACK_ID, LeadFilter, SpoofMemory, StockAccManager,
  get_phys, get_raw, lead_drel, mirror_frames, parse_das3, parse_das4, patch_frame,
  vrel_from_window,
)
from opendbc.car.chrysler.values import CAR, DBC


def _crc_ok(addr, dat):
  return dat[-1] == chrysler_checksum(addr, None, bytearray(dat))


def _params(alpha_long=True):
  fingerprint = gen_empty_fingerprint()
  CP = CarInterface.get_params(CAR.RAM_HD_5TH_GEN, fingerprint, [], alpha_long=alpha_long, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.RAM_HD_5TH_GEN, fingerprint, [], alpha_long=alpha_long, is_release_sp=False, docs=False)
  return CP, CP_SP


class TestRamHdRadarSpoofFrames(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])

  def _esp1(self, counter=3, pedal=0, speed=80):
    _, dat, _ = self.packer.make_can_msg("ESP_1", 0, {
      "Brake_Pedal_State": pedal, "Brake_State": pedal, "Vehicle_Speed": speed, "COUNTER": counter,
    })
    return dat

  def _esp2(self, counter=4):
    _, dat, _ = self.packer.make_can_msg("ESP_2", 0, {"COUNTER": counter, "ACC_TORQUE_REQ": 0})
    return dat

  def _esp8(self, counter=5, pressure=200, speed=80):
    _, dat, _ = self.packer.make_can_msg("ESP_8", 0, {
      "BRK_PRESSURE": pressure, "Vehicle_Speed": speed, "COUNTER": counter,
    })
    return dat

  def _ecm2(self, counter=6, override=0):
    _, dat, _ = self.packer.make_can_msg("ECM_2", 0, {"CRUISE_OVERRIDE": override, "COUNTER": counter})
    return dat

  def _das3(self, active=1, available=1, decel_req=0, decel=3.9943, torque=0.0, counter=1):
    _, dat, _ = self.packer.make_can_msg("DAS_3", 2, {
      "ACC_ACTIVE": active, "ACC_AVAILABLE": available, "ACC_DECEL_REQ": decel_req,
      "ACC_DECEL": decel, "ENGINE_TORQUE_REQUEST": torque,
      "ENGINE_TORQUE_REQUEST_MAX": active, "DISABLE_FUEL_SHUTOFF": active, "COUNTER": counter,
    })
    return dat

  def test_passthrough_when_stock_inactive(self):
    mem = SpoofMemory()
    das3 = parse_das3(self._das3(active=0, available=0))
    for addr, real in ((ESP_1_ADDR, self._esp1()), (ESP_2_ADDR, self._esp2()),
                       (ESP_8_ADDR, self._esp8()), (ECM_2_ADDR, self._ecm2())):
      out = patch_frame(addr, real, das3, mem)
      self.assertEqual(out[:-1], real[:-1], hex(addr))
      self.assertTrue(_crc_ok(addr, out))
      self.assertEqual(get_raw(out, {ESP_1_ADDR: "ESP_1", ESP_2_ADDR: "ESP_2", ESP_8_ADDR: "ESP_8", ECM_2_ADDR: "ECM_2"}[addr], "COUNTER"),
                       get_raw(real, {ESP_1_ADDR: "ESP_1", ESP_2_ADDR: "ESP_2", ESP_8_ADDR: "ESP_8", ECM_2_ADDR: "ECM_2"}[addr], "COUNTER"))

  def test_patched_fields_counter_and_checksum(self):
    mem = SpoofMemory()
    das3 = parse_das3(self._das3(active=1, available=1, decel_req=1, decel=-1.0, torque=-80.0))
    # seed delay with an earlier inactive-max frame
    mem.prev_das3 = parse_das3(self._das3(active=0, available=1, counter=0))

    esp1 = patch_frame(ESP_1_ADDR, self._esp1(counter=7, pedal=0), das3, mem)
    self.assertEqual(get_raw(esp1, "ESP_1", "ACC_Enabled"), 1)
    self.assertEqual(get_raw(esp1, "ESP_1", "ACC_Engaged"), 1)
    self.assertEqual(get_raw(esp1, "ESP_1", "BRAKE_PRESSED_ACC"), 1)
    self.assertEqual(get_raw(esp1, "ESP_1", "COUNTER"), 7)
    self.assertTrue(_crc_ok(ESP_1_ADDR, esp1))
    # delayed Brake_State: first patched frame has last_brake_pressed_acc False, pedal 0
    self.assertEqual(get_raw(esp1, "ESP_1", "Brake_State"), 0)
    esp1b = patch_frame(ESP_1_ADDR, self._esp1(counter=8, pedal=0), das3, mem)
    self.assertEqual(get_raw(esp1b, "ESP_1", "Brake_State"), 1)

    esp2 = patch_frame(ESP_2_ADDR, self._esp2(counter=9), das3, mem)
    self.assertEqual(get_raw(esp2, "ESP_2", "ACC_TORQUE_REQ"), get_raw(das3.raw, "DAS_3", "ENGINE_TORQUE_REQUEST"))
    self.assertEqual(get_raw(esp2, "ESP_2", "DISABLE_FUEL_SHUTOFF"), 1)
    # delayed max / DAS_REQ from prev_das3 (inactive)
    self.assertEqual(get_raw(esp2, "ESP_2", "ACC_TORQUE_REQ_MAX"), 0)
    self.assertEqual(get_raw(esp2, "ESP_2", "DAS_REQ_ACTIVE"), 0)
    self.assertEqual(get_raw(esp2, "ESP_2", "COUNTER"), 9)
    self.assertTrue(_crc_ok(ESP_2_ADDR, esp2))

    real8 = self._esp8(counter=2, pressure=400, speed=90)
    esp8 = patch_frame(ESP_8_ADDR, real8, das3, mem)
    self.assertEqual(get_raw(esp8, "ESP_8", "Vehicle_Speed"), get_raw(real8, "ESP_8", "Vehicle_Speed"))
    self.assertEqual(get_raw(esp8, "ESP_8", "BRK_PRESSURE"), min(1600, int(650 * abs(das3.acc_decel))))
    self.assertEqual(get_raw(esp8, "ESP_8", "COUNTER"), 2)
    self.assertTrue(_crc_ok(ESP_8_ADDR, esp8))

    ecm = patch_frame(ECM_2_ADDR, self._ecm2(counter=1, override=0), das3, mem)
    self.assertEqual(get_raw(ecm, "ECM_2", "CRUISE_OVERRIDE"), 1 if SPOOF_GAS_OVERRIDE else 0)
    self.assertEqual(get_raw(ecm, "ECM_2", "COUNTER"), 1)
    self.assertTrue(_crc_ok(ECM_2_ADDR, ecm))

  def test_untouched_bytes_identical_on_passthrough(self):
    mem = SpoofMemory()
    real = self._esp1(counter=1, speed=42)
    out = patch_frame(ESP_1_ADDR, real, parse_das3(self._das3(active=0, available=0)), mem)
    self.assertEqual(out, real)

  def test_mirror_sends_bus_2(self):
    mem = SpoofMemory()
    frames = [(ESP_1_ADDR, self._esp1()), (ECM_2_ADDR, self._ecm2())]
    sends = mirror_frames(frames, parse_das3(self._das3()), mem)
    self.assertEqual([s[2] for s in sends], [2, 2])
    self.assertEqual([s[0] for s in sends], [ESP_1_ADDR, ECM_2_ADDR])

  def test_inactive_acc_torque_raw(self):
    mem = SpoofMemory()
    das3 = parse_das3(self._das3(active=0, available=1))
    out = patch_frame(ESP_2_ADDR, self._esp2(), das3, mem)
    self.assertEqual(get_raw(out, "ESP_2", "ACC_TORQUE_REQ"), 0x1FFF)


class TestRamHdRadarInterface(unittest.TestCase):
  def _das4(self, packer, state, lead, counter_unused=0):
    values = {
      "ACC_STATE": state, "SPEED_DIGITAL": lead, "FCW_BRAKE_DISABLED": 1,
      "ACC_SET_SPEED_MPH": 65, "ACC_SET_SPEED_KPH": 105,
      "ACC_HUD_MODE": 2, "ACC_DISTANCE_CONFIG_2": 3,
    }
    return packer.make_can_msg("DAS_4", 2, values)

  def test_radar_unavailable_only_cleared_for_ram_hd_spoof(self):
    CP, CP_SP = _params(True)
    if RADAR_SPOOF_ENABLED:
      self.assertFalse(CP.radarUnavailable)
    CP1500 = CarInterface.get_params(CAR.RAM_1500_5TH_GEN, gen_empty_fingerprint(), [], True, False, False)
    self.assertTrue(CP1500.radarUnavailable)

  def test_parse_valid_lead_and_vrel(self):
    CP, CP_SP = _params(True)
    RI = RadarInterface(CP, CP_SP)
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    # Need two frames so the parser accepts DAS_4 if it ever grows a counter; DAS_4 has none.
    last = None
    for i, dist in enumerate((40, 39, 38, 37, 36, 35, 34, 33, 32, 31, 30, 29)):
      last = RI.update([(i * 60_000_000, [self._das4(packer, 4, dist)])])
    self.assertIsNotNone(last)
    self.assertEqual(len(last.points), 1)
    pt = last.points[0]
    self.assertEqual(pt.trackId, TRACK_ID)
    self.assertAlmostEqual(pt.dRel, 29 - LEAD_BIAS_M, places=5)
    self.assertEqual(pt.yRel, 0.0)
    measured = getattr(pt, "measured", None)
    if measured is None:
      measured = pt.deprecated.measured
    self.assertTrue(measured)
    self.assertLess(pt.vRel, 0.0)

  def test_invalid_byte_or_state_drops_track(self):
    CP, CP_SP = _params(True)
    RI = RadarInterface(CP, CP_SP)
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    RI.update([(0, [self._das4(packer, 4, 40)])])
    dropped = RI.update([(60_000_000, [self._das4(packer, 4, 0xFE)])])
    self.assertEqual(list(dropped.points), [])
    RI.update([(120_000_000, [self._das4(packer, 4, 40)])])
    dropped = RI.update([(180_000_000, [self._das4(packer, 3, 40)])])
    self.assertEqual(list(dropped.points), [])

  def test_range_rate_constant_closing_jump_and_handover(self):
    from opendbc.car.chrysler.ram_hd_radar_spoof import RamHdLeadSelector, ram_hd_fuse_lead
    filt = LeadFilter()
    # 1 m quantized range closing at 2 m/s, sampled at 16.67 Hz.
    v = 0.0
    d = 40.0
    t = 0.0
    for _ in range(30):
      t += 0.06
      d -= 2.0 * 0.06
      v = filt.update(t, float(int(d)))
    self.assertAlmostEqual(v, -2.0, delta=0.3)

    v = filt.update(t + 0.06, float(int(d)) - 8.0)
    self.assertEqual(len(filt.samples), 1)
    self.assertIsNone(v)
    self.assertIsNone(filt.last_vrel)
    self.assertTrue(filt.jumped)

    sel = RamHdLeadSelector()
    vision = _lead(32.0, v_rel=-0.4)
    radar = _lead(32.2, v_rel=-2.0, radar=True)
    radar["vLead"] = 25.0 - 2.0
    radar["vLeadK"] = radar["vLead"]
    first = ram_hd_fuse_lead(vision, radar, sel, dt=0.05)
    # Handover blends from vision toward radar. The first step is one blend increment, not a jump to radar.
    self.assertGreater(first["vRel"], -2.0)
    self.assertLess(first["vRel"], -0.4)
    prev = first["vRel"]
    for _ in range(12):
      out = ram_hd_fuse_lead(vision, radar, sel, dt=0.05)
      self.assertLessEqual(abs(out["vRel"] - prev), 0.2)
      prev = out["vRel"]
    self.assertAlmostEqual(prev, -2.0, delta=0.05)
    self.assertAlmostEqual(out["vLead"], 25.0 - 2.0, places=5)
    self.assertAlmostEqual(out["aLeadK"], vision["aLeadK"])

  def test_range_rate_start_and_jump_do_not_report_zero(self):
    from opendbc.car.chrysler.ram_hd_radar_spoof import RamHdLeadSelector, ram_hd_fuse_lead
    filt = LeadFilter()
    # Track start: fewer than 3 samples, and under 0.6 s, must not invent a zero speed.
    self.assertIsNone(filt.update(0.00, 40.0))
    self.assertIsNone(filt.update(0.06, 39.0))
    self.assertIsNone(filt.update(0.12, 39.0))
    self.assertIsNone(filt.last_vrel)

    sel = RamHdLeadSelector()
    vision = _lead(32.0, v_rel=-1.6)
    radar = _lead(32.2, v_rel=0.0, radar=True)
    radar["vRelValid"] = False
    radar["vLead"] = 25.0
    out = ram_hd_fuse_lead(vision, radar, sel, dt=0.05)
    self.assertAlmostEqual(out["vRel"], -1.6, places=5)
    self.assertNotEqual(out["vRel"], 0.0)

    # Jump with vision: radar speed is invalid, fusion keeps the camera speed, not the previous car.
    filt = LeadFilter()
    t = 0.0
    d = 40.0
    est = None
    for _ in range(16):
      t += 0.06
      d += 1.84 * 0.06
      est = filt.update(t, float(int(d)))
    self.assertIsNotNone(est)
    self.assertGreater(est, 1.0)
    self.assertIsNone(filt.update(t + 0.06, float(int(d)) - 8.0))
    self.assertIsNone(filt.last_vrel)
    vision = _lead(32.0, v_rel=-1.6)
    radar = _lead(24.0, v_rel=filt.conservative_vrel(), radar=True)
    radar["vRelValid"] = False
    radar["vLead"] = 25.0 + radar["vRel"]
    jumped = ram_hd_fuse_lead(vision, radar, RamHdLeadSelector(), dt=0.05)
    self.assertAlmostEqual(jumped["vRel"], -1.6, places=5)
    self.assertNotAlmostEqual(jumped["vRel"], est, places=2)

    # Jump with no vision: more closing of the previous estimate and 0, never the previous opening speed.
    self.assertAlmostEqual(filt.conservative_vrel(), 0.0, places=5)
    radar_only = _lead(24.0, v_rel=filt.conservative_vrel(), radar=True)
    radar_only["vRelValid"] = False
    radar_only["vLead"] = 25.0 + radar_only["vRel"]
    only = ram_hd_fuse_lead(None, radar_only, RamHdLeadSelector(), dt=0.05)
    self.assertAlmostEqual(only["vRel"], 0.0, places=5)
    self.assertLess(only["vRel"], est)

  def test_radar_only_start_holds_matching_speed_until_the_window_is_ready(self):
    from opendbc.car.chrysler.ram_hd_radar_spoof import VREL_MAX_MPS, RamHdLeadSelector, ram_hd_fuse_lead
    filt = LeadFilter()
    self.assertIsNone(filt.update(0.00, 40.0))
    self.assertEqual(filt.conservative_vrel(), 0.0)
    # One 1 m quantized step in 60 ms is -16.7 m/s. Warm-up must not publish that.
    self.assertIsNone(filt.update(0.06, 39.0))
    self.assertEqual(filt.conservative_vrel(), 0.0)
    self.assertNotAlmostEqual(filt.conservative_vrel(), (39.0 - 40.0) / 0.06, places=1)
    radar = _lead(39.0, v_rel=filt.conservative_vrel(), radar=True)
    radar["vRelValid"] = False
    radar["vLead"] = 25.0
    out = ram_hd_fuse_lead(None, radar, RamHdLeadSelector(), dt=0.05)
    self.assertAlmostEqual(out["vRel"], 0.0, places=5)

    # A ready estimate is clamped to the plausible range.
    wild = LeadFilter()
    t = 0.0
    d = 80.0
    est = None
    for _ in range(16):
      t += 0.06
      d -= 4.0
      est = wild.update(t, d)
    self.assertIsNotNone(est)
    self.assertLessEqual(abs(est), VREL_MAX_MPS)
    self.assertAlmostEqual(est, -VREL_MAX_MPS, places=5)

  def test_jump_without_vision_clamps_the_previous_estimate(self):
    filt = LeadFilter()
    filt.jumped = True
    filt.pre_jump_vrel = -80.0
    self.assertAlmostEqual(filt.conservative_vrel(), -40.0, places=5)
    filt.pre_jump_vrel = -1.6
    self.assertAlmostEqual(filt.conservative_vrel(), -1.6, places=5)
    filt.pre_jump_vrel = 1.84
    self.assertAlmostEqual(filt.conservative_vrel(), 0.0, places=5)

  def test_lead_drel_and_regression(self):
    self.assertIsNone(lead_drel(0x00))
    self.assertIsNone(lead_drel(0xFE))
    self.assertIsNone(lead_drel(0xFF))
    self.assertEqual(LEAD_BIAS_M, 0.0)
    self.assertAlmostEqual(lead_drel(3), 3.0)
    self.assertAlmostEqual(lead_drel(40), 40.0)
    self.assertEqual(lead_drel(0), None)
    samples = deque((i * 0.06, 50.0 - i) for i in range(10))
    self.assertAlmostEqual(vrel_from_window(samples), -1.0 / 0.06, places=5)
    filt = LeadFilter()
    v = 0.0
    for i in range(20):
      v = filt.update(i * 0.06, 80.0 - 0.5 * i)
    self.assertLess(v, 0.0)


class TestStockAccManager(unittest.TestCase):
  def _das4(self, state=3, gap=1, speed=50, fault=0):
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    _, dat, _ = packer.make_can_msg("DAS_4", 2, {
      "ACC_STATE": state, "ACC_DISTANCE_CONFIG_2": gap, "ACC_SET_SPEED_MPH": speed,
      "ACC_FAULTED": fault, "FCW_BRAKE_DISABLED": 1, "ACC_HUD_MODE": 1,
    })
    return parse_das4(dat)

  def test_engage_pulse_rate_limit_and_give_up(self):
    mgr = StockAccManager()
    das4 = self._das4(state=3)
    pulses = []
    held = 0
    t = 0.0
    prev = False
    for _ in range(40):
      inj = mgr.update(t, True, True, das4, 20.0, 20.0)
      if inj["decel"]:
        held += 1
        mgr.consume_injected_frame()
        if not prev:
          pulses.append(t)
      prev = bool(inj["decel"])
      t += 0.02
    self.assertGreaterEqual(held, 3)
    self.assertGreaterEqual(len(pulses), 1)
    for a, b in zip(pulses, pulses[1:], strict=False):
      self.assertGreaterEqual(b - a, 2.0 - 1e-6)
    # keep going until give up
    while not mgr.gave_up and t < 40:
      inj = mgr.update(t, True, True, das4, 20.0, 20.0)
      if inj["decel"]:
        mgr.consume_injected_frame()
      t += 0.02
    self.assertTrue(mgr.gave_up)
    self.assertEqual(mgr.tries, 8)

  def test_fault_stops_tries(self):
    mgr = StockAccManager()
    inj = mgr.update(0.0, True, True, self._das4(fault=1), 20.0, 20.0)
    self.assertFalse(any(inj.values()))
    self.assertTrue(mgr.gave_up)

  def test_gap_and_setspeed_pulses_when_engaged(self):
    mgr = StockAccManager()
    engaged = self._das4(state=4, gap=0, speed=40)
    for _ in range(3):
      inj = mgr.update(0.0, True, True, engaged, 20.0, 20.0)
      self.assertTrue(inj["dist_inc"])
      mgr.consume_injected_frame()
    inj = mgr.update(0.02, True, True, engaged, 20.0, 20.0)
    self.assertFalse(any(inj.values()))
    # after gap is 3, raise set speed
    mgr2 = StockAccManager()
    engaged = self._das4(state=4, gap=3, speed=40)
    inj = mgr2.update(0.0, True, True, engaged, 25.0, 25.0)
    self.assertTrue(inj["accel"])

  def test_no_pulses_when_op_disengaged(self):
    mgr = StockAccManager()
    inj = mgr.update(0.0, False, True, self._das4(), 20.0, 20.0)
    self.assertFalse(any(inj.values()))

  def test_two_frames_do_not_extend_a_three_frame_pulse(self):
    mgr = StockAccManager()
    das4 = self._das4(state=3)
    injected = 0
    # Two mirrored frames per 100 Hz cycle, four cycles: a 3-frame pulse must stop at 3.
    for cycle in range(4):
      inj = mgr.update(cycle * 0.01, True, True, das4, 20.0, 20.0)
      for _ in range(2):
        if inj and any(inj.values()) and mgr.hold_left > 0:
          injected += 1
          mgr.consume_injected_frame()
    self.assertEqual(injected, 3)
    self.assertEqual(mgr.hold_left, 0)

  def test_discard_pulse_on_cancel_main_off_and_disengage(self):
    mgr = StockAccManager()
    das4 = self._das4(state=3)
    mgr.update(0.0, True, True, das4, 20.0, 20.0)
    self.assertEqual(mgr.hold_left, 3)
    mgr.discard_pulse()
    self.assertEqual(mgr.hold_left, 0)
    self.assertFalse(any(mgr.update(0.02, True, True, das4, 20.0, 20.0).values()) and mgr.hold_left > 0)
    mgr.update(3.0, True, True, das4, 20.0, 20.0)
    self.assertGreater(mgr.hold_left, 0)
    inj = mgr.update(3.02, True, False, das4, 20.0, 20.0)
    self.assertEqual(mgr.hold_left, 0)
    self.assertFalse(any(inj.values()))
    mgr.update(6.0, True, True, das4, 20.0, 20.0)
    mgr.update(6.02, False, True, das4, 20.0, 20.0)
    self.assertEqual(mgr.hold_left, 0)


def _lead(d_rel, v_rel=-1.0, a_lead=0.0, radar=False, prob=0.9):
  return {
    "dRel": d_rel, "yRel": 0.2, "vRel": v_rel, "vLead": 20.0 + v_rel, "vLeadK": 20.0 + v_rel,
    "aLeadK": a_lead, "aLeadTau": 0.3, "modelProb": prob, "present": True,
    "radar": radar, "radarTrackId": TRACK_ID if radar else -1,
  }


class TestRamHdLeadFallback(unittest.TestCase):
  def test_blend_weight_and_hysteresis(self):
    from opendbc.car.chrysler.ram_hd_radar_spoof import (
      RAM_HD_RADAR_ENTER_M, RAM_HD_RADAR_PREFER_M, RAM_HD_VISION_ENTER_M,
      RamHdLeadSelector, ram_hd_radar_blend_weight,
    )
    self.assertAlmostEqual(RAM_HD_RADAR_PREFER_M, 22.9)
    self.assertEqual(ram_hd_radar_blend_weight(RAM_HD_VISION_ENTER_M), 0.0)
    self.assertEqual(ram_hd_radar_blend_weight(RAM_HD_RADAR_ENTER_M), 1.0)
    mid = 0.5 * (RAM_HD_VISION_ENTER_M + RAM_HD_RADAR_ENTER_M)
    self.assertAlmostEqual(ram_hd_radar_blend_weight(mid), 0.5)
    self.assertEqual(ram_hd_radar_blend_weight(10.0), 0.0)
    self.assertEqual(ram_hd_radar_blend_weight(40.0), 1.0)

    sel = RamHdLeadSelector()
    self.assertFalse(sel.update(22.0))
    # still vision until radar dRel exceeds 24.5
    self.assertFalse(sel.update(24.0))
    self.assertTrue(sel.update(24.6))
    # stays radar until below 21.3
    self.assertTrue(sel.update(22.0))
    self.assertFalse(sel.update(21.2))

  def test_fuse_radar_alone_vision_alone_and_blend(self):
    from opendbc.car.chrysler.ram_hd_radar_spoof import RamHdLeadSelector, ram_hd_fuse_lead
    sel = RamHdLeadSelector()
    radar = _lead(40.0, v_rel=-3.0, radar=True, prob=0.55)
    vision = _lead(18.0, v_rel=-0.4, a_lead=-0.2)
    # radar alone
    out = ram_hd_fuse_lead(None, radar, sel)
    self.assertTrue(out["radar"])
    self.assertAlmostEqual(out["dRel"], 40.0)
    # vision alone
    sel.reset()
    out = ram_hd_fuse_lead(vision, None, sel)
    self.assertFalse(out["radar"])
    self.assertAlmostEqual(out["dRel"], 18.0)
    # both, far and disagree: radar, dRel is radar (weight 1)
    sel.reset()
    out = ram_hd_fuse_lead(vision, radar, sel)
    self.assertTrue(out["radar"])
    self.assertAlmostEqual(out["dRel"], 40.0)
    # both, close and disagree: vision kinematics, dRel is vision (weight 0)
    sel.reset()
    close_radar = _lead(15.0, v_rel=-4.0, radar=True)
    close_vision = _lead(8.0, v_rel=-0.5, a_lead=-0.3)
    out = ram_hd_fuse_lead(close_vision, close_radar, sel)
    self.assertFalse(out["radar"])
    self.assertAlmostEqual(out["dRel"], 8.0)
    self.assertAlmostEqual(out["vRel"], -0.5)
    # disagreeing targets are never blended
    sel.reset()
    band_radar = _lead(30.0, v_rel=-2.0, radar=True)
    band_vision = _lead(10.0, v_rel=-0.2)
    out = ram_hd_fuse_lead(band_vision, band_radar, sel)
    self.assertTrue(out["radar"])
    self.assertAlmostEqual(out["dRel"], 30.0)

  def test_close_agree_returns_vision_unchanged(self):
    from opendbc.car.chrysler.ram_hd_radar_spoof import RamHdLeadSelector, ram_hd_fuse_lead
    sel = RamHdLeadSelector()
    radar = _lead(15.0, v_rel=-4.0, radar=True)
    vision = _lead(14.0, v_rel=-0.5, a_lead=-0.3)
    out = ram_hd_fuse_lead(vision, radar, sel)
    self.assertFalse(out["radar"])
    self.assertAlmostEqual(out["dRel"], 14.0)
    self.assertAlmostEqual(out["vRel"], -0.5)
    self.assertAlmostEqual(out["yRel"], vision["yRel"])

  def test_agree_far_blends_drel_and_uses_vision_kinematics(self):
    from opendbc.car.chrysler.ram_hd_radar_spoof import RamHdLeadSelector, ram_hd_fuse_lead
    sel = RamHdLeadSelector()
    radar = _lead(30.0, v_rel=-5.0, a_lead=1.5, radar=True)
    vision = _lead(28.0, v_rel=-1.1, a_lead=-0.4)
    prev = None
    last = None
    for _ in range(12):
      last = ram_hd_fuse_lead(vision, radar, sel, dt=0.05)
      if prev is not None:
        self.assertLessEqual(abs(last["dRel"] - prev), abs(30.0 - 28.0) + 1e-6)
      prev = last["dRel"]
    self.assertAlmostEqual(last["dRel"], 30.0, places=3)
    self.assertAlmostEqual(last["vRel"], -5.0)
    self.assertAlmostEqual(last["aLeadK"], -0.4)
    self.assertTrue(last["radar"])

  def test_hysteresis_does_not_flip_inside_the_band(self):
    from opendbc.car.chrysler.ram_hd_radar_spoof import RamHdLeadSelector, ram_hd_fuse_lead
    sel = RamHdLeadSelector()
    vision = _lead(12.0, v_rel=-0.3)
    # start far: radar mode. 40 vs 12 disagree, so radar is returned unblended.
    ram_hd_fuse_lead(vision, _lead(40.0, radar=True), sel)
    self.assertTrue(sel.prefer_radar)
    # drop into the band but stay above 21.3: still radar mode
    out = ram_hd_fuse_lead(vision, _lead(22.0, radar=True), sel)
    self.assertTrue(sel.prefer_radar)
    self.assertTrue(out["radar"])
    self.assertAlmostEqual(out["dRel"], 22.0)
    # cross below 21.3: vision unchanged
    out = ram_hd_fuse_lead(vision, _lead(21.0, radar=True), sel)
    self.assertFalse(sel.prefer_radar)
    self.assertFalse(out["radar"])
    self.assertAlmostEqual(out["dRel"], 12.0)

  def test_driver_main_off_follows_das3_without_latch(self):
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x23A] = 8
    CP = CarInterface.get_params(CAR.RAM_HD_5TH_GEN, fingerprint, [], alpha_long=True, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.RAM_HD_5TH_GEN, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    ctr = 0

    def step(available, onoff=0):
      nonlocal ctr
      ctr = (ctr + 1) & 0xF
      das = packer.make_can_msg("DAS_3", 2, {"ACC_AVAILABLE": int(available), "COUNTER": ctr})
      btn = packer.make_can_msg(CI.CS.cruise_btns, 0, {"ACC_OnOff": int(onoff), "COUNTER": ctr})
      CS, _ = CI.update([(0, [das, btn])])
      return CS

    CS = step(1)
    self.assertTrue(CS.cruiseState.available)
    # Driver main-off press must not keep available up, and must not re-latch.
    CS = step(1, onoff=1)
    self.assertTrue(CS.cruiseState.available)
    CS = step(0, onoff=0)
    self.assertFalse(CS.cruiseState.available)
    self.assertFalse(CI.CS.stock_acc_available)
    self.assertFalse(hasattr(CI.CS, "spoof_main_latched") and CI.CS.spoof_main_latched)

  def test_esp2_delayed_fields_follow_previous_control_cycle(self):
    # ca79fbc57 timing: ESP_2 is patched from the DAS_3 stored at the end of the previous
    # 100 Hz cycle, so delayed bits catch up on the next cycle (~10 ms), not the next DAS_3.
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    _, idle, _ = packer.make_can_msg("DAS_3", 2, {
      "ACC_ACTIVE": 0, "ACC_AVAILABLE": 1, "ENGINE_TORQUE_REQUEST_MAX": 0, "ACC_DECEL_REQ": 0, "COUNTER": 1,
    })
    _, braking, _ = packer.make_can_msg("DAS_3", 2, {
      "ACC_ACTIVE": 1, "ACC_AVAILABLE": 1, "ENGINE_TORQUE_REQUEST_MAX": 1,
      "ACC_DECEL_REQ": 1, "ACC_DECEL": -1.0, "COUNTER": 2,
    })
    _, esp2, _ = packer.make_can_msg("ESP_2", 0, {"COUNTER": 3})
    mem = SpoofMemory()
    first = mirror_frames([(ESP_2_ADDR, esp2)], parse_das3(idle), mem)
    self.assertEqual(get_raw(first[0][1], "ESP_2", "ACC_TORQUE_REQ_MAX"), 0)
    self.assertEqual(mem.prev_das3.raw, idle)
    # New DAS_3 arrives this cycle: delayed fields still show the previous cycle's DAS_3.
    second = mirror_frames([(ESP_2_ADDR, esp2)], parse_das3(braking), mem)
    self.assertEqual(get_raw(second[0][1], "ESP_2", "ACC_TORQUE_REQ_MAX"), 0)
    self.assertEqual(get_raw(second[0][1], "ESP_2", "DAS_REQ_ACTIVE"), 0)
    self.assertEqual(mem.prev_das3.raw, braking)
    # Next control cycle, same DAS_3: delayed fields have caught up.
    third = mirror_frames([(ESP_2_ADDR, esp2)], parse_das3(braking), mem)
    self.assertEqual(get_raw(third[0][1], "ESP_2", "ACC_TORQUE_REQ_MAX"), 1)
    self.assertEqual(get_raw(third[0][1], "ESP_2", "DAS_REQ_ACTIVE"), 1)

  def test_skip_inject_while_driver_button_pressed(self):
    from opendbc.car.chrysler.ram_hd_radar_spoof import driver_button_pressed
    self.assertFalse(driver_button_pressed({"ACC_Cancel": 0, "ACC_OnOff": 0}))
    self.assertTrue(driver_button_pressed({"ACC_Distance_Inc": 1}))
    self.assertTrue(driver_button_pressed({"ACC_OnOff": 1}))

  def test_controller_discards_pulse_on_cancel_and_does_not_resume(self):
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x23A] = 8
    CP = CarInterface.get_params(CAR.RAM_HD_5TH_GEN, fingerprint, [], alpha_long=True, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, CAR.RAM_HD_5TH_GEN, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
    CI = CarInterface(CP, CP_SP)
    CI.update([])
    packer = CANPacker(DBC[CAR.RAM_HD_5TH_GEN][Bus.pt])
    # Main on, stock not engaged, so the manager wants a SET pulse.
    _, das4, _ = packer.make_can_msg("DAS_4", 2, {
      "ACC_STATE": 3, "ACC_DISTANCE_CONFIG_2": 1, "ACC_SET_SPEED_MPH": 50,
      "FCW_BRAKE_DISABLED": 1, "ACC_HUD_MODE": 1,
    })
    CI.CS.spoof_das4_dat = das4
    CI.CS.stock_acc_available = True
    CI.CS.out.cruiseState.available = True
    CC = structs.CarControl()
    CC.enabled = True
    CC.longActive = True

    def buttons(counter, cancel=False):
      CI.update([(0, [
        packer.make_can_msg("DAS_3", 2, {"ACC_AVAILABLE": 1, "COUNTER": counter}),
        packer.make_can_msg("CRUISE_BUTTONS", 0, {"COUNTER": counter}),
      ])])
      CI.CS.spoof_das4_dat = das4
      CI.CS.out.cruiseState.available = True
      CC.cruiseControl.cancel = cancel
      _, sends = CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
      return [msg for msg in sends if msg[0] == 0x23A]

    buttons(1)
    first = buttons(2)
    self.assertEqual(len(first), 1)
    self.assertEqual(first[0][1][0] & 0x08, 0x08)
    self.assertGreater(CI.CC.stock_acc_mgr.hold_left, 0)
    cancelled = buttons(3, cancel=True)
    self.assertEqual(cancelled[0][1][0] & 0x08, 0)
    self.assertEqual(CI.CC.stock_acc_mgr.hold_left, 0)
    resumed = buttons(4, cancel=False)
    self.assertEqual(resumed[0][1][0] & 0x08, 0)
    self.assertEqual(CI.CC.stock_acc_mgr.hold_left, 0)

  def test_radard_fallback_source_is_ram_hd_gated(self):
    src = (Path(__file__).resolve().parents[5] / "openpilot/selfdrive/controls/radard.py").read_text()
    self.assertIn("ram_hd_lead_fallback", src)
    self.assertIn("ram_hd_fuse_lead", src)
    self.assertIn("radar_enabled", src)
    self.assertIn("ram_hd_tracks_for_lead_two", src)
    self.assertIn("ram_hd_drop_duplicate_lead_two", src)
    self.assertIn("lead_one_out = ram_hd_lead_fallback", src)
    self.assertIn("ram_hd_drop_duplicate_lead_two(lead_one_out, lead_two)", src)
    self.assertNotIn("ram_hd_drop_duplicate_lead_two(self.radar_state.leadOne", src)
    self.assertNotIn("ram_hd_should_prefer_vision", src)

  def test_lead_two_excludes_synthetic_track_and_same_car(self):
    from opendbc.car.chrysler.ram_hd_radar_spoof import (
      ram_hd_drop_duplicate_lead_two, ram_hd_tracks_for_lead_two,
    )
    tracks = {TRACK_ID: "radar", 7: "other"}
    self.assertEqual(ram_hd_tracks_for_lead_two(tracks, True), {7: "other"})
    self.assertEqual(ram_hd_tracks_for_lead_two(tracks, False), tracks)

    lead_one = {"present": True, "dRel": 27.5, "radar": False}
    same = {"present": True, "dRel": 24.5, "radar": True, "radarTrackId": TRACK_ID}
    self.assertFalse(ram_hd_drop_duplicate_lead_two(lead_one, same)["present"])
    vision_same = {"present": True, "dRel": 31.0, "radar": False, "radarTrackId": -1}
    lead_one_close = {"present": True, "dRel": 27.5}
    self.assertFalse(ram_hd_drop_duplicate_lead_two(lead_one_close, vision_same)["present"])
    farther = {"present": True, "dRel": 40.0, "radar": False, "radarTrackId": -1}
    self.assertTrue(ram_hd_drop_duplicate_lead_two(lead_one, farther)["present"])

    # radard assigns the fallback dict onto a capnp builder. The helper must accept that builder.
    from openpilot.cereal import log
    radar_state = log.RadarState.new_message()
    radar_state.leadOne = {"present": True, "dRel": 27.5, "radarTrackId": -1}
    lead_two = {"present": True, "dRel": 28.0, "radar": False, "radarTrackId": -1}
    dropped = ram_hd_drop_duplicate_lead_two(radar_state.leadOne, lead_two)
    self.assertFalse(dropped["present"])
    kept = ram_hd_drop_duplicate_lead_two(radar_state.leadOne, farther)
    self.assertTrue(kept["present"])

    # Radar leadOne: a camera leadTwo beyond the vision zone is the same car reading long.
    radar_one = {"present": True, "dRel": 30.0, "radar": True, "radarTrackId": TRACK_ID}
    far_camera = {"present": True, "dRel": 38.0, "radar": False, "radarTrackId": -1}
    self.assertFalse(ram_hd_drop_duplicate_lead_two(radar_one, far_camera)["present"])
    close_camera = {"present": True, "dRel": 18.0, "radar": False, "radarTrackId": -1}
    self.assertTrue(ram_hd_drop_duplicate_lead_two(radar_one, close_camera)["present"])
    # Vision leadOne still keeps a farther second lead.
    self.assertTrue(ram_hd_drop_duplicate_lead_two(lead_one, farther)["present"])


if __name__ == "__main__":
  unittest.main()
