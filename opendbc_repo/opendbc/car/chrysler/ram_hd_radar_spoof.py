"""Ram HD experimental radar spoof: keep stock ACC alive so DAS_4 byte 7 reports lead distance.

Panda, in Ram HD long mode, stops forwarding ESP_1 (0x140), ESP_2 (0x10C), ESP_8 (0x11C) and
ECM_2 (0x120) from bus 0 to the DASM on bus 2. This module rebuilds those frames for bus 2.

Every received bus-0 frame is copied 1:1 (same counter). While stock ACC is in play the copy
is patched so the DASM sees ESP/ECM feedback that matches its own DAS_3, plus CRUISE_OVERRIDE
so it does not brake. Otherwise the copy is a pass-through with a recomputed checksum.

Stall risk: if carcontroller stops sending, the DASM loses ESP/ECM at 50 Hz and will fault.
These copies must go out every control cycle that received a real frame, including when
openpilot is disengaged.

Never rewrite vehicle speed, wheel speeds, ORC/IMU, or anything sent to bus 0.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

from opendbc.can.dbc import DBC
from opendbc.can.packer import set_value
from opendbc.car.chrysler.chryslercan import chrysler_checksum
from opendbc.car.common.conversions import Conversions as CV

# Module constants. No new Params keys.
RADAR_SPOOF_ENABLED = True
SPOOF_GAS_OVERRIDE = True

ESP_1_ADDR = 0x140
ESP_2_ADDR = 0x10C
ESP_8_ADDR = 0x11C
ECM_2_ADDR = 0x120
DAS_3_ADDR = 0x1F4
DAS_4_ADDR = 0x1F5

SPOOF_BUS0_ADDRS = {
  ESP_1_ADDR: 8,
  ESP_2_ADDR: 8,
  ESP_8_ADDR: 8,
  ECM_2_ADDR: 7,
}
SPOOF_BUS2_ADDRS = {
  DAS_3_ADDR: 8,
  DAS_4_ADDR: 8,
}

DBC_NAME = "chrysler_ram_hd_generated"
# Jan 1 drive: raw DAS_4 byte 7 is a median 0.59 m short of the camera.
# The previous 0.9 m subtraction made radar 1.49 m short, so use the raw distance.
LEAD_BIAS_M = 0.0
LEAD_TWO_SAME_M = 5.0
LEAD_INVALID = (0x00, 0xFE, 0xFF)
VREL_WINDOW_S = 1.2
VREL_JUMP_M = 5.0
VREL_MIN_SAMPLES = 3
VREL_MIN_SPAN_S = 0.6
VREL_MAX_MPS = 40.0
DAS_4_HZ = 16.67
TRACK_ID = 1

# Stock ACC management
ENGAGE_PULSE_S = 2.0
ENGAGE_MAX_TRIES = 8
GAP_PULSE_S = 0.5
SET_SPEED_PULSE_S = 0.5
SET_SPEED_MARGIN_MPH = 5.0
STOCK_GAP_INDEX = 3  # 4 bars, longest
DT_CTRL = 0.01
PULSE_FRAMES = 3  # real driver presses last 3-10 frames; ~60 ms at 50 Hz

# Button bits in cruise-button byte 0 / byte 1, matching the DBC.
BTN_ACCEL = 0x04
BTN_DECEL = 0x08  # SET- on this truck
BTN_RESUME = 0x10
BTN_DIST_INC = 0x01  # byte 1 bit 0


def spoof_active(CP) -> bool:
  return bool(RADAR_SPOOF_ENABLED and CP.openpilotLongitudinalControl and
              getattr(CP, "carFingerprint", "") == "RAM_HD_5TH_GEN")


def radar_enabled(CP) -> bool:
  return bool(RADAR_SPOOF_ENABLED and getattr(CP, "carFingerprint", "") == "RAM_HD_5TH_GEN")


def _dbc() -> DBC:
  return DBC(DBC_NAME)


def _sig(msg: str, name: str):
  return _dbc().name_to_msg[msg].sigs[name]


def get_raw(dat: bytes, msg: str, name: str) -> int:
  return _sig(msg, name).get_raw_value(dat)


def get_phys(dat: bytes, msg: str, name: str) -> float:
  sig = _sig(msg, name)
  raw = sig.get_raw_value(dat)
  if sig.is_signed and raw >= (1 << (sig.size - 1)):
    raw -= 1 << sig.size
  return raw * sig.factor + sig.offset


def set_raw(dat: bytearray, msg: str, name: str, raw: int) -> None:
  set_value(dat, _sig(msg, name), int(raw))


def set_phys(dat: bytearray, msg: str, name: str, phys: float) -> None:
  sig = _sig(msg, name)
  ival = int(round((phys - sig.offset) / sig.factor))
  if ival < 0:
    ival = (1 << sig.size) + ival
  set_value(dat, sig, ival)


def apply_checksum(addr: int, dat: bytearray) -> bytes:
  dat[-1] = chrysler_checksum(addr, None, dat)
  return bytes(dat)


def capture_frames(can_packets) -> tuple[list[tuple[int, bytes]], bytes | None, bytes | None]:
  """Bus-0 copies of the four spoof IDs this cycle (oldest first), plus latest bus-2 DAS_3/DAS_4."""
  bus0: list[tuple[int, bytes]] = []
  das3 = None
  das4 = None
  for _nanos, frames in can_packets:
    for address, dat, src in frames:
      src = int(src)
      if src >= 128:
        continue
      payload = bytes(dat)
      if src == 0 and address in SPOOF_BUS0_ADDRS and len(payload) == SPOOF_BUS0_ADDRS[address]:
        bus0.append((int(address), payload))
      elif src == 2 and address == DAS_3_ADDR and len(payload) == 8:
        das3 = payload
      elif src == 2 and address == DAS_4_ADDR and len(payload) == 8:
        das4 = payload
  return bus0, das3, das4


@dataclass
class Das3State:
  raw: bytes
  acc_available: bool
  acc_active: bool
  acc_decel_req: bool
  acc_decel: float
  torque_raw: int
  torque_max: bool
  fuel_shutoff: bool
  brk_prep: bool
  collision_brk_prep: bool

  @property
  def in_play(self) -> bool:
    return self.acc_available or self.acc_active

  @property
  def decel_active(self) -> bool:
    return self.acc_active and self.acc_decel_req


def parse_das3(dat: bytes | None) -> Das3State | None:
  if dat is None or len(dat) != 8:
    return None
  return Das3State(
    raw=dat,
    acc_available=bool(get_raw(dat, "DAS_3", "ACC_AVAILABLE")),
    acc_active=bool(get_raw(dat, "DAS_3", "ACC_ACTIVE")),
    acc_decel_req=bool(get_raw(dat, "DAS_3", "ACC_DECEL_REQ")),
    acc_decel=get_phys(dat, "DAS_3", "ACC_DECEL"),
    torque_raw=get_raw(dat, "DAS_3", "ENGINE_TORQUE_REQUEST"),
    torque_max=bool(get_raw(dat, "DAS_3", "ENGINE_TORQUE_REQUEST_MAX")),
    fuel_shutoff=bool(get_raw(dat, "DAS_3", "DISABLE_FUEL_SHUTOFF")),
    brk_prep=bool(get_raw(dat, "DAS_3", "ACC_BRK_PREP")),
    collision_brk_prep=bool(get_raw(dat, "DAS_3", "COLLISION_BRK_PREP")),
  )


@dataclass
class Das4State:
  raw: bytes
  acc_state: int
  acc_faulted: bool
  gap_index: int
  set_speed_mph: float
  lead_byte: int

  @property
  def engaged(self) -> bool:
    return self.acc_state == 4


def parse_das4(dat: bytes | None) -> Das4State | None:
  if dat is None or len(dat) != 8:
    return None
  return Das4State(
    raw=dat,
    acc_state=int(get_raw(dat, "DAS_4", "ACC_STATE")),
    acc_faulted=bool(get_raw(dat, "DAS_4", "ACC_FAULTED")),
    gap_index=int(get_raw(dat, "DAS_4", "ACC_DISTANCE_CONFIG_2")),
    set_speed_mph=get_phys(dat, "DAS_4", "ACC_SET_SPEED_MPH"),
    lead_byte=int(dat[7]),
  )


@dataclass
class SpoofMemory:
  """One-frame delay state for ESP fields the DASM expects lagged."""
  prev_das3: Das3State | None = None
  last_brake_pressed_acc: bool = False
  last_esp1: bytes | None = None


def stock_in_play(das3: Das3State | None) -> bool:
  return das3 is not None and das3.in_play


def patch_esp1(real: bytes, das3: Das3State | None, mem: SpoofMemory) -> bytes:
  dat = bytearray(real)
  if stock_in_play(das3):
    assert das3 is not None
    set_raw(dat, "ESP_1", "ACC_Enabled", 1 if das3.acc_available else 0)
    set_raw(dat, "ESP_1", "ACC_Engaged", 1 if das3.acc_active else 0)
    brake_pressed_acc = das3.decel_active
    set_raw(dat, "ESP_1", "BRAKE_PRESSED_ACC", 1 if brake_pressed_acc else 0)
    pedal = get_raw(real, "ESP_1", "Brake_Pedal_State") == 1
    delayed = mem.last_brake_pressed_acc
    set_raw(dat, "ESP_1", "Brake_State", 1 if (pedal or delayed) else 0)
    mem.last_brake_pressed_acc = brake_pressed_acc
  return apply_checksum(ESP_1_ADDR, dat)


def patch_esp2(real: bytes, das3: Das3State | None, mem: SpoofMemory) -> bytes:
  dat = bytearray(real)
  if stock_in_play(das3):
    assert das3 is not None
    delayed = mem.prev_das3 if mem.prev_das3 is not None else das3
    if das3.acc_active:
      set_raw(dat, "ESP_2", "ACC_TORQUE_REQ", das3.torque_raw)
    else:
      set_raw(dat, "ESP_2", "ACC_TORQUE_REQ", 0x1FFF)
    set_raw(dat, "ESP_2", "DISABLE_FUEL_SHUTOFF", 1 if das3.fuel_shutoff else 0)
    set_raw(dat, "ESP_2", "ACC_TORQUE_REQ_MAX", 1 if delayed.torque_max else 0)
    set_raw(dat, "ESP_2", "DAS_REQ_ACTIVE", 1 if delayed.decel_active else 0)
    set_raw(dat, "ESP_2", "ACC_BRK_PREP", 1 if das3.brk_prep else 0)
    set_raw(dat, "ESP_2", "COLLISION_BRK_PREP", 1 if das3.collision_brk_prep else 0)
  return apply_checksum(ESP_2_ADDR, dat)


def patch_esp8(real: bytes, das3: Das3State | None, brake_pedal: bool) -> bytes:
  dat = bytearray(real)
  # Vehicle_Speed, Vehicle_Stopped, BRAKE_PEDAL stay as received.
  if stock_in_play(das3) and not brake_pedal:
    assert das3 is not None
    if not das3.acc_decel_req:
      pressure = 0
    else:
      pressure = int(max(0, min(1600, int(650 * abs(das3.acc_decel)))))
    set_raw(dat, "ESP_8", "BRK_PRESSURE", pressure)
  return apply_checksum(ESP_8_ADDR, dat)


def patch_ecm2(real: bytes, das3: Das3State | None) -> bytes:
  dat = bytearray(real)
  if SPOOF_GAS_OVERRIDE and stock_in_play(das3):
    set_raw(dat, "ECM_2", "CRUISE_OVERRIDE", 1)
  return apply_checksum(ECM_2_ADDR, dat)


def patch_frame(addr: int, real: bytes, das3: Das3State | None, mem: SpoofMemory) -> bytes:
  if addr == ESP_1_ADDR:
    out = patch_esp1(real, das3, mem)
    mem.last_esp1 = real
    return out
  if addr == ESP_2_ADDR:
    return patch_esp2(real, das3, mem)
  if addr == ESP_8_ADDR:
    pedal = False
    if mem.last_esp1 is not None:
      pedal = get_raw(mem.last_esp1, "ESP_1", "Brake_Pedal_State") == 1
    return patch_esp8(real, das3, pedal)
  if addr == ECM_2_ADDR:
    return patch_ecm2(real, das3)
  raise ValueError(f"not a spoof address: {addr:#x}")


def mirror_frames(bus0_frames: list[tuple[int, bytes]], das3: Das3State | None,
                  mem: SpoofMemory) -> list[tuple[int, bytes, int]]:
  """1:1 bus-2 copies. Always sent in long mode because forwarding is blocked."""
  sends = []
  for addr, real in bus0_frames:
    sends.append((addr, patch_frame(addr, real, das3, mem), 2))
  # Record this cycle's DAS_3 after the copies go out, so the next 100 Hz cycle
  # sees it as the one-frame delay. Holding prev until the next DAS_3 adds ~20 ms.
  if das3 is not None:
    mem.prev_das3 = das3
  return sends


def lead_drel(byte7: int) -> float | None:
  if byte7 in LEAD_INVALID:
    return None
  return max(0.0, float(byte7) - LEAD_BIAS_M)


def ram_hd_tracks_for_lead_two(tracks: dict, enabled: bool) -> dict:
  """leadTwo must not see the synthetic DASM track. That target is leadOne."""
  if not enabled:
    return tracks
  return {tid: track for tid, track in tracks.items() if tid != TRACK_ID}


def _lead_field(lead, name, default=None):
  """Read a lead field from a dict or a capnp reader/builder."""
  if isinstance(lead, dict):
    return lead.get(name, default)
  return getattr(lead, name, default)


def ram_hd_drop_duplicate_lead_two(lead_one, lead_two):
  """Drop leadTwo when it is the same car as leadOne, or the synthetic radar track.

  When leadOne is radar-sourced, a leadTwo beyond the vision zone is the camera
  reading long on that same car. leadTwo inside the vision zone is kept.
  """
  if not _lead_field(lead_two, "present"):
    return lead_two
  if _lead_field(lead_two, "radarTrackId") == TRACK_ID:
    return {"present": False}
  if _lead_field(lead_one, "present") and abs(float(_lead_field(lead_one, "dRel")) - float(_lead_field(lead_two, "dRel"))) <= LEAD_TWO_SAME_M:
    return {"present": False}
  if (_lead_field(lead_one, "present") and _lead_field(lead_one, "radar") and
      float(_lead_field(lead_two, "dRel")) > RAM_HD_VISION_ENTER_M):
    return {"present": False}
  return lead_two


def _clamp_vrel(v_rel: float) -> float:
  return float(max(-VREL_MAX_MPS, min(VREL_MAX_MPS, v_rel)))


def vrel_from_window(samples: deque[tuple[float, float]]) -> float:
  """Linear regression slope of dRel vs time. samples are (t, dRel)."""
  n = len(samples)
  if n < 3:
    return 0.0
  t0 = samples[0][0]
  ts = [t - t0 for t, _ in samples]
  ds = [d for _, d in samples]
  t_mean = sum(ts) / n
  d_mean = sum(ds) / n
  var_t = sum((t - t_mean) ** 2 for t in ts)
  if var_t < 1e-9:
    return 0.0
  cov = sum((t - t_mean) * (d - d_mean) for t, d in zip(ts, ds, strict=True))
  return cov / var_t


@dataclass
class LeadFilter:
  samples: deque[tuple[float, float]] = field(default_factory=lambda: deque())
  last_vrel: float | None = None
  jumped: bool = False
  pre_jump_vrel: float | None = None

  def ready(self) -> bool:
    if len(self.samples) < VREL_MIN_SAMPLES:
      return False
    return (self.samples[-1][0] - self.samples[0][0]) >= VREL_MIN_SPAN_S

  def update(self, t: float, d_rel: float) -> float | None:
    """Range rate once the window is long enough. None means the radar speed is still warming up."""
    if self.samples and abs(d_rel - self.samples[-1][1]) > VREL_JUMP_M:
      # New target. Drop the previous car's samples and do not keep its speed as a valid estimate.
      self.samples.clear()
      self.pre_jump_vrel = self.last_vrel
      self.last_vrel = None
      self.jumped = True
    self.samples.append((t, d_rel))
    while self.samples and (t - self.samples[0][0]) > VREL_WINDOW_S:
      self.samples.popleft()
    if not self.ready():
      return None
    self.last_vrel = _clamp_vrel(vrel_from_window(self.samples))
    self.jumped = False
    self.pre_jump_vrel = None
    return self.last_vrel

  def conservative_vrel(self) -> float:
    """Radar-only warm-up speed. Never a two-sample difference, and never an unclamped previous speed."""
    if self.jumped:
      # More closing of the previous estimate and 0. Clamp that estimate to the plausible range first.
      prev = 0.0 if self.pre_jump_vrel is None else _clamp_vrel(self.pre_jump_vrel)
      return min(prev, 0.0)
    # Track start: assume the lead is matching speed until the regression window is ready.
    return 0.0

  def reset(self) -> None:
    self.samples.clear()
    self.last_vrel = None
    self.jumped = False
    self.pre_jump_vrel = None


@dataclass
class StockAccManager:
  """Engage stock ACC and keep gap / set speed so DAS_4 byte 7 stays populated."""
  tries: int = 0
  last_engage_t: float = -1e9
  last_gap_t: float = -1e9
  last_speed_t: float = -1e9
  gave_up: bool = False
  was_engaged: bool = False
  hold_left: int = 0
  hold: dict = field(default_factory=dict)

  def reset_engagement(self) -> None:
    self.tries = 0
    self.gave_up = False
    self.was_engaged = False
    self.hold_left = 0
    self.hold = {}

  def consume_injected_frame(self) -> None:
    if self.hold_left > 0:
      self.hold_left -= 1
      if self.hold_left == 0:
        self.hold = {}

  def discard_pulse(self) -> None:
    """Drop a held or deferred pulse. Do not resume it after cancel, main-off, or disengage."""
    self.hold_left = 0
    self.hold = {}

  def _rate_ok(self, now: float, last: float, period: float) -> bool:
    return (now - last) >= period - 1e-9

  def update(self, now: float, op_long_engaged: bool, main_on: bool, das4: Das4State | None,
             v_ego: float, op_set_speed: float) -> dict:
    """Return button inject flags: accel/decel/resume/dist_inc.

    A pulse is held for PULSE_FRAMES mirrored frames (~60 ms). Rate limits apply
    between pulse starts. Driver SET bits stay stripped by the mirror.
    """
    inject = {"accel": False, "decel": False, "resume": False, "dist_inc": False}
    if not op_long_engaged or not main_on:
      self.discard_pulse()
      if not op_long_engaged:
        self.reset_engagement()
      return inject
    if self.hold_left > 0:
      return dict(self.hold)
    if das4 is None:
      return inject
    if das4.acc_faulted:
      if not self.gave_up:
        self.gave_up = True
      return inject
    if das4.engaged:
      self.was_engaged = True
      self.tries = 0
    elif self.was_engaged:
      # Stock cancelled after we had it engaged: stop trying this engagement.
      self.gave_up = True
      self.was_engaged = False
      return inject
    if self.gave_up:
      return inject

    started = None
    if (not das4.engaged) and main_on:
      if self.tries >= ENGAGE_MAX_TRIES:
        self.gave_up = True
        return inject
      if self._rate_ok(now, self.last_engage_t, ENGAGE_PULSE_S):
        # SET- (ACC_Decel) engages stock ACC at the current speed.
        inject["decel"] = True
        self.tries += 1
        self.last_engage_t = now
        started = inject
    elif das4.engaged and das4.gap_index != STOCK_GAP_INDEX:
      if self._rate_ok(now, self.last_gap_t, GAP_PULSE_S):
        inject["dist_inc"] = True
        self.last_gap_t = now
        started = inject
    elif das4.engaged:
      v_mph = v_ego * CV.MS_TO_MPH
      op_mph = op_set_speed * CV.MS_TO_MPH if op_set_speed > 0 else 0.0
      target = max(v_mph, op_mph) + SET_SPEED_MARGIN_MPH
      if das4.set_speed_mph + 0.5 < target and self._rate_ok(now, self.last_speed_t, SET_SPEED_PULSE_S):
        inject["accel"] = True
        self.last_speed_t = now
        started = inject

    if started is not None:
      self.hold = dict(started)
      self.hold_left = PULSE_FRAMES
      return dict(started)
    return inject


RAM_HD_RADAR_MODEL_PROB = 0.55
RADAR_TO_CAMERA = 1.52

# 75 ft. Beyond this the stock radar lead is preferred; closer in, vision is preferred.
RAM_HD_RADAR_PREFER_M = 22.9
# Hysteresis around that line so the choice does not flip-flop: enter radar above 24.5 m,
# return to vision below 21.3 m. dRel is blended across the same band.
RAM_HD_RADAR_ENTER_M = 24.5
RAM_HD_VISION_ENTER_M = 21.3
# "Roughly agree": ranges within 5 m. Radar dRel is kept (1 m steps, bias already removed);
# vision vRel / aLeadK are used because radar vRel is a derivative of those 1 m steps at 16.67 Hz.
RAM_HD_RANGE_AGREE_M = 5.0


def ram_hd_radar_blend_weight(radar_drel: float) -> float:
  """0 at/below the vision-enter range, 1 at/above the radar-enter range, linear between."""
  span = RAM_HD_RADAR_ENTER_M - RAM_HD_VISION_ENTER_M
  return float(min(1.0, max(0.0, (radar_drel - RAM_HD_VISION_ENTER_M) / span)))


BLEND_RATE_S = 0.5
FUSE_DT = 0.05  # radard lead update period


class RamHdLeadSelector:
  """Hysteresis for Ram HD radar vs vision. First sample uses the 22.9 m line."""

  def __init__(self):
    self.prefer_radar: bool | None = None
    self.weight: float | None = None
    self.last_vrel: float | None = None

  def update(self, radar_drel: float) -> bool:
    was = self.prefer_radar
    if self.prefer_radar is None:
      self.prefer_radar = radar_drel >= RAM_HD_RADAR_PREFER_M
    elif self.prefer_radar:
      if radar_drel < RAM_HD_VISION_ENTER_M:
        self.prefer_radar = False
    elif radar_drel > RAM_HD_RADAR_ENTER_M:
      self.prefer_radar = True
    if self.prefer_radar and not was:
      self.weight = 0.0
    if not self.prefer_radar:
      self.weight = 0.0
    return bool(self.prefer_radar)

  def step_weight(self, target: float, dt: float = FUSE_DT) -> float:
    if self.weight is None:
      self.weight = 0.0
    max_step = max(dt, 0.0) / BLEND_RATE_S
    self.weight += max(-max_step, min(max_step, target - self.weight))
    self.weight = float(min(1.0, max(0.0, self.weight)))
    return self.weight

  def reset(self) -> None:
    self.prefer_radar = None
    self.weight = None
    self.last_vrel = None


def ram_hd_fuse_lead(vision: dict | None, radar: dict | None, selector: RamHdLeadSelector,
                    dt: float = FUSE_DT) -> dict:
  """Pick leadOne for Ram HD.

  No radar track: vision (or empty). No vision lead: radar alone.
  Closer than the vision zone (not prefer_radar): vision unchanged.
  prefer_radar and ranges agree within 5 m: dRel blended with a weight that
  rate-limits over 0.5 s. vRel / vLead / vLeadK blend from vision toward the
  radar range rate with that same weight. aLeadK and yRel stay on vision.
  Not agree: dRel is radar, never blended; speed still blends so the handover
  does not step. Vision remains the sole source inside the vision zone.
  """
  if radar is None:
    selector.reset()
    return vision if vision is not None else {"present": False}
  if vision is None or not vision.get("present"):
    out = dict(radar)
    out["present"] = True
    out["radar"] = True
    # Radar-only warm-up: the interface already published a conservative speed for this target.
    # Do not substitute a speed held from a previous target.
    if radar.get("vRelValid", True):
      selector.last_vrel = float(radar["vRel"])
    out.pop("vRelValid", None)
    return out

  radar_d = float(radar["dRel"])
  vision_d = float(vision["dRel"])
  prefer_radar = selector.update(radar_d)
  if not prefer_radar:
    return dict(vision)

  agree = abs(radar_d - vision_d) <= RAM_HD_RANGE_AGREE_M
  weight = selector.step_weight(ram_hd_radar_blend_weight(radar_d), dt)
  if agree:
    out = dict(radar)
    out["dRel"] = (1.0 - weight) * vision_d + weight * radar_d
  else:
    out = dict(radar)
    out["dRel"] = radar_d
  # Warm-up after start or a jump: radar speed is invalid, so a vision lead keeps its own vRel.
  speed_weight = weight if radar.get("vRelValid", True) else 0.0
  if radar.get("vRelValid", True):
    selector.last_vrel = float(radar["vRel"])
  _blend_radar_speed(out, vision, radar, speed_weight)
  # aLeadK stays on vision while a camera lead is present. A range-rate accel from 1 m steps
  # is not clearly better, so the conservative choice is the vision lead accel.
  out["aLeadK"] = float(vision["aLeadK"])
  out["aLeadTau"] = float(vision.get("aLeadTau", radar.get("aLeadTau", 0.3)))
  out["yRel"] = float(vision["yRel"])
  out["present"] = True
  out["radar"] = True
  out.pop("vRelValid", None)
  return out


def _blend_radar_speed(out: dict, vision: dict, radar: dict, weight: float) -> None:
  """Blend vision vRel toward the radar range rate with the same weight as dRel."""
  v_ego = float(radar["vLead"]) - float(radar["vRel"])
  v_rel = (1.0 - weight) * float(vision["vRel"]) + weight * float(radar["vRel"])
  out["vRel"] = v_rel
  out["vLead"] = v_ego + v_rel
  out["vLeadK"] = v_ego + v_rel


def driver_button_pressed(real: dict) -> bool:
  """True if the real wheel-button frame has any driver button down."""
  return any(real.get(sig) for sig in (
    "ACC_Cancel", "ACC_Distance_Dec", "ACC_Accel", "ACC_Decel", "ACC_Resume",
    "Cruise_OnOff", "ACC_OnOff", "ACC_Distance_Inc",
  ))


def apply_inject(real: dict, inject: dict) -> dict:
  """Copy of parsed button signals with spoof pulses applied. Driver SET stays cleared by the caller."""
  out = dict(real)
  if inject.get("decel"):
    out["ACC_Decel"] = 1
  if inject.get("accel"):
    out["ACC_Accel"] = 1
  if inject.get("resume"):
    out["ACC_Resume"] = 1
  if inject.get("dist_inc"):
    out["ACC_Distance_Inc"] = 1
  return out
