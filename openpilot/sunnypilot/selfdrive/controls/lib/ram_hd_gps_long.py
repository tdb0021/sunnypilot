"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ram HD GPS slowdowns and traffic-light coasting.

Python-only longitudinal helper: match the truck to a stored commute path, ease
down to a posted slowdown, and coast toward mapped traffic lights. Steering is
untouched. Any failure falls back to the planner's normal output.
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

MPH_TO_MS = 0.44704
MAX_CROSS_TRACK_M = 40.0
MAX_HEADING_ERR_DEG = 60.0
LEAVE_PATH_HOLD_S = 1.5
GPS_STALE_S = 2.0
GPS_MAX_ACCURACY_M = 30.0
GPS_MAX_BEARING_ACCURACY_DEG = 45.0
MIN_BEARING_SPEED_MS = 1.5
COAST_END_M = 90.0  # ~300 ft before the light, normal control resumes
SLOWDOWN_DECEL = 1.0  # m/s^2
SLOWDOWN_MARGIN_M = 25.0
COAST_ACCEL = -0.25  # m/s^2, closed-throttle coast; friction brake enters at -0.7
RELEASE_ACCEL = 0.8  # m/s^2 equivalent, used to ramp the speed cap back up
HOLD_SPEED_TAU = 1.0  # s, gentle hold if still above the cap at the spot

# gpsLocationExternal is the 10 Hz u-blox service on comma 3X (UbloxAvailable).
# gpsLocation is the 1 Hz qcom/qectel fallback. Prefer a live external fix.
GPS_SERVICES = ("gpsLocationExternal", "gpsLocation")


def _finite(x) -> bool:
  try:
    return math.isfinite(float(x))
  except (TypeError, ValueError):
    return False


def wrap_deg(delta: float) -> float:
  return (delta + 180.0) % 360.0 - 180.0


def heading_error_deg(a: float, b: float) -> float:
  return abs(wrap_deg(a - b))


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  r = 6371000.0
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dphi = math.radians(lat2 - lat1)
  dlmb = math.radians(lon2 - lon1)
  a = math.sin(dphi / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dlmb / 2.0) ** 2
  return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


def _enu_m(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
  east = (lon - lon0) * 111320.0 * math.cos(math.radians(lat0))
  north = (lat - lat0) * 110540.0
  return east, north


def _segment_heading_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float | None:
  east, north = _enu_m(lat2, lon2, lat1, lon1)
  if east * east + north * north < 1e-4:
    return None
  return math.degrees(math.atan2(east, north)) % 360.0


def load_spots(path: str | Path | None = None) -> dict:
  spots_path = Path(path) if path is not None else Path(__file__).with_name("ram_hd_gps_spots.json")
  with open(spots_path, encoding="utf-8") as f:
    data = json.load(f)
  if not isinstance(data, dict) or "slowdowns" not in data or "lights" not in data:
    raise ValueError("gps spots file is missing slowdowns/lights")
  return data


@dataclass
class PathMatch:
  on_path: bool
  cross_track_m: float
  along_m: float
  path_heading_deg: float
  heading_err_deg: float


@dataclass
class GpsFix:
  latitude: float
  longitude: float
  bearing_deg: float
  speed_ms: float
  has_fix: bool
  horizontal_accuracy: float
  bearing_accuracy_deg: float
  age_s: float
  source: str = ""

  @property
  def usable(self) -> bool:
    if not self.has_fix:
      return False
    if not (_finite(self.latitude) and _finite(self.longitude) and _finite(self.bearing_deg)):
      return False
    if abs(self.latitude) < 1e-6 and abs(self.longitude) < 1e-6:
      return False
    if self.age_s > GPS_STALE_S:
      return False
    if self.horizontal_accuracy > GPS_MAX_ACCURACY_M:
      return False
    return True

  @property
  def heading_reliable(self) -> bool:
    if not _finite(self.bearing_deg):
      return False
    if self.speed_ms < MIN_BEARING_SPEED_MS:
      return True  # caller holds last heading / last match at crawl speed
    if self.bearing_accuracy_deg >= 180.0:
      return False
    if self.bearing_accuracy_deg > GPS_MAX_BEARING_ACCURACY_DEG:
      return False
    return True


@dataclass
class GpsLongCommand:
  active: bool = False
  mode: str = "none"  # none | slowdown | coast | hold | release
  v_cap: float = math.inf
  a_limit: float = math.inf  # upper bound on planner accel; +inf means no cap
  a_request: float | None = None  # optional decel request; planner still wins if lower
  label: str = ""
  feature_id: str = ""
  along_m: float = 0.0
  cancelled: bool = False


def match_path(lat: float, lon: float, bearing_deg: float, path: list, *,
               max_cross_track_m: float = MAX_CROSS_TRACK_M,
               max_heading_err_deg: float = MAX_HEADING_ERR_DEG) -> PathMatch:
  """Project a fix onto a sampled path. on_path requires proximity and heading."""
  if not path:
    return PathMatch(False, math.inf, 0.0, 0.0, 180.0)

  best = None
  for i in range(len(path) - 1):
    lat1, lon1, m1 = path[i]
    lat2, lon2, m2 = path[i + 1]
    east, north = _enu_m(lon=lon, lat=lat, lat0=lat1, lon0=lon1)
    seg_e, seg_n = _enu_m(lon=lon2, lat=lat2, lat0=lat1, lon0=lon1)
    seg2 = seg_e * seg_e + seg_n * seg_n
    if seg2 < 1e-6:
      t = 0.0
      xt = math.hypot(east, north)
      along = float(m1)
      heading = None
    else:
      t = max(0.0, min(1.0, (east * seg_e + north * seg_n) / seg2))
      xt = math.hypot(east - t * seg_e, north - t * seg_n)
      along = float(m1) + t * (float(m2) - float(m1))
      heading = _segment_heading_deg(lat1, lon1, lat2, lon2)
    if best is None or xt < best[0]:
      best = (xt, along, heading, i)

  xt, along, heading, idx = best
  if heading is None:
    heading = _heading_near(path, idx)
  herr = heading_error_deg(bearing_deg, heading)
  on_path = xt <= max_cross_track_m and herr <= max_heading_err_deg
  return PathMatch(on_path, xt, along, heading, herr)


def _heading_near(path: list, idx: int) -> float:
  for j in range(max(0, idx - 3), min(len(path) - 1, idx + 4)):
    h = _segment_heading_deg(path[j][0], path[j][1], path[j + 1][0], path[j + 1][1])
    if h is not None:
      return h
  return 0.0


def decel_distance_m(v_ego: float, v_target: float, decel: float = SLOWDOWN_DECEL) -> float:
  if v_ego <= v_target or decel <= 0.0:
    return 0.0
  return (v_ego * v_ego - v_target * v_target) / (2.0 * decel)


def _sm_get(sm, key, default=None):
  try:
    return sm[key]
  except Exception:
    return default


def _service_age_s(sm, service: str, now: float) -> float:
  recv = getattr(sm, "recv_time", None)
  if isinstance(recv, dict) and service in recv:
    t = float(recv.get(service) or 0.0)
    if t <= 0.0:
      return 1e9
    return max(0.0, now - t)
  # Dict-style planner tests have no recv_time; treat a present message as fresh.
  return 0.0


def read_gps_fix(sm, now: float | None = None) -> GpsFix | None:
  """Read the GPS source this device publishes. Prefer gpsLocationExternal."""
  now = time.monotonic() if now is None else now
  candidates: list[GpsFix] = []
  for service in GPS_SERVICES:
    msg = _sm_get(sm, service)
    if msg is None:
      continue
    try:
      fix = GpsFix(
        latitude=float(msg.latitude),
        longitude=float(msg.longitude),
        bearing_deg=float(msg.bearingDeg),
        speed_ms=float(getattr(msg, "speed", 0.0) or 0.0),
        has_fix=bool(msg.hasFix),
        horizontal_accuracy=float(getattr(msg, "horizontalAccuracy", 0.0) or 0.0),
        bearing_accuracy_deg=float(getattr(msg, "bearingAccuracyDeg", 0.0) or 0.0),
        age_s=_service_age_s(sm, service, now),
        source=service,
      )
    except Exception:
      continue
    candidates.append(fix)
    if fix.usable:
      return fix
  return candidates[0] if candidates else None


@dataclass
class _Track:
  last_on_path_t: float = -1e9
  last_along_m: float = 0.0
  last_heading_deg: float = 0.0
  cancelled: bool = False
  passed: bool = False
  seen: bool = False


@dataclass
class RamHdGpsLong:
  enabled: bool = True
  spots: dict = field(default_factory=load_spots)
  command: GpsLongCommand = field(default_factory=GpsLongCommand)
  _slow: dict = field(default_factory=dict)
  _lights: dict = field(default_factory=dict)
  _v_cap: float = math.inf
  _releasing: bool = False
  _last_mode: str = "none"
  _last_label: str = ""

  def __post_init__(self):
    for s in self.spots.get("slowdowns", []):
      self._slow[int(s["id"])] = _Track()
    for s in self.spots.get("lights", []):
      self._lights[int(s["id"])] = _Track()

  def reset(self) -> None:
    self.command = GpsLongCommand()
    self._v_cap = math.inf
    self._releasing = False
    self._last_mode = "none"
    self._last_label = ""
    for tr in list(self._slow.values()) + list(self._lights.values()):
      tr.last_on_path_t = -1e9
      tr.cancelled = False
      tr.passed = False
      tr.seen = False

  def update_from_sm(self, sm, v_ego: float, gas_pressed: bool, dt: float,
                     now: float | None = None) -> GpsLongCommand:
    try:
      if not self.enabled:
        self.command = GpsLongCommand()
        return self.command
      now = time.monotonic() if now is None else now
      fix = read_gps_fix(sm, now)
      return self.update(fix, v_ego, gas_pressed, dt, now)
    except Exception:
      self.command = GpsLongCommand()
      return self.command

  def update(self, fix: GpsFix | None, v_ego: float, gas_pressed: bool, dt: float,
             now: float | None = None) -> GpsLongCommand:
    try:
      return self._update(fix, v_ego, gas_pressed, dt, now)
    except Exception:
      self.command = GpsLongCommand()
      return self.command

  def _update(self, fix: GpsFix | None, v_ego: float, gas_pressed: bool, dt: float,
              now: float | None) -> GpsLongCommand:
    now = time.monotonic() if now is None else now
    dt = max(float(dt), 1e-3)
    v_ego = max(0.0, float(v_ego))

    if fix is None or not fix.usable or not fix.heading_reliable:
      return self._release(dt, reason="gps")

    slow_cmd = self._update_slowdowns(fix, v_ego, now, dt)
    coast_cmd = self._update_lights(fix, v_ego, gas_pressed, now)

    cmd = self._combine(slow_cmd, coast_cmd)
    if cmd.active:
      self._releasing = False
      self._v_cap = cmd.v_cap
      self._last_mode = cmd.mode
      self._last_label = cmd.label
      self.command = cmd
      return cmd

    if cmd.cancelled:
      # Gas cancelled this light for the current pass; keep the flag visible.
      self._last_mode = "none"
      self._last_label = ""
      self.command = cmd
      return cmd

    if self._last_mode in ("slowdown", "hold", "coast", "release") and (
        math.isfinite(self._v_cap) or self._releasing):
      return self._release(dt, reason="path")

    self.command = GpsLongCommand()
    self._last_mode = "none"
    self._last_label = ""
    return self.command

  def _combine(self, slow: GpsLongCommand, coast: GpsLongCommand) -> GpsLongCommand:
    if slow.active and coast.active:
      # Slowdown is the tighter longitudinal request; coast never raises accel.
      a_limit = min(slow.a_limit, coast.a_limit)
      a_request = slow.a_request
      if coast.a_request is not None:
        a_request = coast.a_request if a_request is None else min(a_request, coast.a_request)
      return GpsLongCommand(
        active=True, mode=slow.mode, v_cap=slow.v_cap, a_limit=a_limit, a_request=a_request,
        label=slow.label, feature_id=slow.feature_id, along_m=slow.along_m,
      )
    if slow.active:
      return slow
    if coast.active or coast.cancelled:
      return coast
    return GpsLongCommand()

  def _update_slowdowns(self, fix: GpsFix, v_ego: float, now: float, dt: float) -> GpsLongCommand:
    best: GpsLongCommand | None = None
    for spot in self.spots.get("slowdowns", []):
      sid = int(spot["id"])
      tr = self._slow[sid]
      match = self._match_feature(fix, spot, tr, now)
      if not match.on_path:
        if tr.seen and (now - tr.last_on_path_t) > LEAVE_PATH_HOLD_S:
          tr.passed = False
          tr.seen = False
        continue

      tr.seen = True
      along = match.along_m
      hold_after = float(spot["hold_after_m"])
      target = float(spot["target_mph"]) * MPH_TO_MS
      path_end = float(spot["path"][-1][2])
      if along > max(hold_after, 0.0) + 40.0 or along >= path_end - 1.0:
        tr.passed = True

      cmd = self._slowdown_command(spot, along, v_ego, target, hold_after)
      if cmd.active and (best is None or cmd.v_cap < best.v_cap):
        best = cmd
    return best or GpsLongCommand()

  def _slowdown_command(self, spot: dict, along: float, v_ego: float, target: float,
                        hold_after: float) -> GpsLongCommand:
    name = str(spot.get("name", f"slowdown {spot['id']}"))
    fid = f"S{spot['id']}"
    dist_to_spot = max(0.0, -along)
    start_m = decel_distance_m(v_ego, target) + SLOWDOWN_MARGIN_M

    if along < 0.0 and dist_to_spot <= start_m and v_ego > target + 0.2:
      dist = max(dist_to_spot, 4.0)
      a_need = (target * target - v_ego * v_ego) / (2.0 * dist)
      a_cmd = max(-SLOWDOWN_DECEL, min(0.0, a_need))
      # Cap the cruise target to the speed this gentle profile can still make.
      v_profile = math.sqrt(max(target * target + 2.0 * SLOWDOWN_DECEL * dist_to_spot, 0.0))
      v_cap = min(v_ego, max(target, v_profile))
      return GpsLongCommand(
        active=True, mode="slowdown", v_cap=v_cap, a_limit=0.0, a_request=a_cmd,
        label=f"SLOW {int(round(spot['target_mph']))}", feature_id=fid, along_m=along,
      )

    if 0.0 <= along <= hold_after:
      a_cmd = None
      if v_ego > target + 0.15:
        a_cmd = max(-SLOWDOWN_DECEL, min(0.0, (target - v_ego) / HOLD_SPEED_TAU))
      return GpsLongCommand(
        active=True, mode="hold", v_cap=target, a_limit=0.0 if v_ego >= target else math.inf,
        a_request=a_cmd, label=f"SLOW {int(round(spot['target_mph']))}",
        feature_id=fid, along_m=along,
      )

    if hold_after < along <= hold_after + 80.0:
      # Smooth return is handled by the release ramp once we leave the hold window.
      return GpsLongCommand()

    # On the approach path but not yet in the decel window: still "matched", not active.
    _ = name
    return GpsLongCommand()

  def _update_lights(self, fix: GpsFix, v_ego: float, gas_pressed: bool, now: float) -> GpsLongCommand:
    best: GpsLongCommand | None = None
    for light in self.spots.get("lights", []):
      lid = int(light["id"])
      tr = self._lights[lid]
      match = self._match_feature(fix, light, tr, now)
      if not match.on_path:
        if tr.seen and (now - tr.last_on_path_t) > LEAVE_PATH_HOLD_S:
          tr.cancelled = False
          tr.passed = False
          tr.seen = False
        continue

      tr.seen = True
      along = match.along_m
      coast_start = float(light["coast_start_m"])
      path_end = float(light["path"][-1][2])
      if along >= path_end - 1.0 or along > 20.0:
        tr.passed = True
        tr.cancelled = False

      in_coast = (-coast_start <= along <= -COAST_END_M) and not tr.passed
      if in_coast and gas_pressed:
        tr.cancelled = True

      if in_coast and not tr.cancelled:
        cmd = GpsLongCommand(
          active=True, mode="coast", v_cap=math.inf, a_limit=COAST_ACCEL, a_request=COAST_ACCEL,
          label="COAST", feature_id=f"L{lid}", along_m=along,
        )
        # Prefer the light we are closest to (largest along, still negative).
        if best is None or along > best.along_m:
          best = cmd
      elif in_coast and tr.cancelled:
        # Stay cancelled for this pass; report so replay/tests can see it.
        if best is None:
          best = GpsLongCommand(
            active=False, mode="none", label="", feature_id=f"L{lid}",
            along_m=along, cancelled=True,
          )
    return best or GpsLongCommand()

  def _match_feature(self, fix: GpsFix, feature: dict, tr: _Track, now: float) -> PathMatch:
    bearing = fix.bearing_deg
    if fix.speed_ms < MIN_BEARING_SPEED_MS and tr.seen:
      bearing = tr.last_heading_deg or bearing
    match = match_path(fix.latitude, fix.longitude, bearing, feature["path"])
    if match.on_path:
      # Along-track must not run backwards through the feature (wrong-way / jump).
      if tr.seen and match.along_m + 35.0 < tr.last_along_m and fix.speed_ms >= MIN_BEARING_SPEED_MS:
        match = PathMatch(False, match.cross_track_m, match.along_m, match.path_heading_deg, match.heading_err_deg)
      else:
        tr.last_on_path_t = now
        tr.last_along_m = match.along_m
        tr.last_heading_deg = match.path_heading_deg
        return match

    # Brief heading/GPS wobble: keep the last lock for LEAVE_PATH_HOLD_S.
    if tr.seen and (now - tr.last_on_path_t) <= LEAVE_PATH_HOLD_S:
      held = match_path(fix.latitude, fix.longitude, tr.last_heading_deg or bearing, feature["path"],
                        max_heading_err_deg=180.0)
      if held.cross_track_m <= MAX_CROSS_TRACK_M * 1.25:
        return PathMatch(True, held.cross_track_m, held.along_m, held.path_heading_deg, held.heading_err_deg)
    return match

  def _release(self, dt: float, reason: str) -> GpsLongCommand:
    if not math.isfinite(self._v_cap) and self._last_mode not in ("coast", "slowdown", "hold", "release"):
      self.command = GpsLongCommand()
      self._last_mode = "none"
      return self.command

    self._releasing = True
    if math.isfinite(self._v_cap):
      self._v_cap += RELEASE_ACCEL * dt
      if self._v_cap > 45.0:  # above any sane set speed used here
        self._v_cap = math.inf
        self._releasing = False
        self._last_mode = "none"
        self._last_label = ""
        self.command = GpsLongCommand()
        return self.command
      cmd = GpsLongCommand(
        active=True, mode="release", v_cap=self._v_cap, a_limit=math.inf, a_request=None,
        label=self._last_label, feature_id="",
      )
      self.command = cmd
      self._last_mode = "release"
      return cmd

    # Coast release: lift the accel cap immediately; coast never stored a speed cap.
    self._releasing = False
    self._last_mode = "none"
    self._last_label = ""
    self.command = GpsLongCommand()
    _ = reason
    return self.command

  def apply(self, a_target: float, v_cruise: float) -> tuple[float, float]:
    """Apply the current command. Never raises speed or accel above the planner."""
    cmd = self.command
    if not cmd.active:
      return a_target, v_cruise
    v_out = v_cruise
    if math.isfinite(cmd.v_cap):
      v_out = min(v_cruise, cmd.v_cap)
    a_out = a_target
    if math.isfinite(cmd.a_limit):
      a_out = min(a_out, cmd.a_limit)
    if cmd.a_request is not None:
      a_out = min(a_out, cmd.a_request)
    return a_out, v_out


def replay_drive(csv_path: str | Path, controller: RamHdGpsLong | None = None) -> list[dict]:
  """Replay a 1 Hz drive CSV through the matcher/controller. Returns per-sample state."""
  import csv

  ctl = controller or RamHdGpsLong()
  rows = list(csv.DictReader(open(csv_path, encoding="utf-8")))
  out = []
  prev_t = None
  for row in rows:
    t = float(row["t_s"])
    dt = 1.0 if prev_t is None else max(t - prev_t, 1e-3)
    prev_t = t
    mph = float(row["mph"])
    fix = GpsFix(
      latitude=float(row["lat"]),
      longitude=float(row["lon"]),
      bearing_deg=float(row["bearing_deg"]),
      speed_ms=max(0.0, mph) * MPH_TO_MS,
      has_fix=True,
      horizontal_accuracy=3.0,
      bearing_accuracy_deg=5.0,
      age_s=0.0,
      source="replay",
    )
    cmd = ctl.update(fix, max(0.0, mph) * MPH_TO_MS, gas_pressed=row["gas"] in ("1", "true", "True"),
                     dt=dt, now=t)
    out.append({
      "t_s": t,
      "mph": mph,
      "gas": int(row["gas"]),
      "long_active": int(row["long_active"]),
      "mode": cmd.mode,
      "active": cmd.active,
      "feature_id": cmd.feature_id,
      "along_m": cmd.along_m,
      "label": cmd.label,
      "cancelled": cmd.cancelled,
      "v_cap": cmd.v_cap,
    })
  return out


def summarize_replay(samples: list[dict], spots: dict | None = None) -> dict:
  spots = spots or load_spots()
  activations: dict[str, list[dict]] = {}
  for s in samples:
    if not s["active"] and not s["cancelled"]:
      continue
    fid = s["feature_id"]
    if not fid:
      continue
    activations.setdefault(fid, []).append(s)

  def clusters(rows: list[dict], gap_s: float = 5.0) -> list[list[dict]]:
    if not rows:
      return []
    groups = [[rows[0]]]
    for row in rows[1:]:
      if row["t_s"] - groups[-1][-1]["t_s"] > gap_s:
        groups.append([row])
      else:
        groups[-1].append(row)
    return groups

  summary = {"slowdowns": [], "lights": [], "false_active": 0}
  expected = {f"S{s['id']}" for s in spots["slowdowns"]} | {f"L{s['id']}" for s in spots["lights"]}
  for fid, rows in activations.items():
    if fid not in expected:
      summary["false_active"] += len(rows)

  for spot in spots["slowdowns"]:
    fid = f"S{spot['id']}"
    rows = [r for r in activations.get(fid, []) if r["active"] and r["mode"] in ("slowdown", "hold")]
    groups = clusters(rows)
    summary["slowdowns"].append({
      "id": fid,
      "name": spot["name"],
      "activations": len(groups),
      "t_start": groups[0][0]["t_s"] if groups else None,
      "t_end": groups[-1][-1]["t_s"] if groups else None,
      "along_start": groups[0][0]["along_m"] if groups else None,
      "along_end": groups[-1][-1]["along_m"] if groups else None,
    })

  for light in spots["lights"]:
    fid = f"L{light['id']}"
    rows = activations.get(fid, [])
    coast_rows = [r for r in rows if r["active"] and r["mode"] == "coast"]
    cancel_rows = [r for r in rows if r["cancelled"]]
    groups = clusters(coast_rows if coast_rows else cancel_rows)
    summary["lights"].append({
      "id": fid,
      "name": light["name"],
      "activations": len(groups),
      "cancelled": bool(cancel_rows) and not coast_rows,
      "gas_cancel": bool(cancel_rows),
      "t_start": groups[0][0]["t_s"] if groups else None,
      "t_end": groups[-1][-1]["t_s"] if groups else None,
      "along_start": groups[0][0]["along_m"] if groups else None,
      "along_end": groups[-1][-1]["along_m"] if groups else None,
    })
  return summary
