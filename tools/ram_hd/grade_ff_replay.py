#!/usr/bin/env python3
"""
Replay Ram HD uphill grade feedforward on a CSV or whitespace table.

Reuses the same v2 shaping as LongControl (GradeFF): learned pitch offset,
1 s pitch low-pass, 1.0 deg deadband, 0.8 m/s^2 cap, 0.5 m/s^3 rate limit,
uphill only, lead gate, set-speed fade, gated on enable / gas / speed / pose.

Pitch sign: positive = nose up = uphill. Default pitch unit is radians
(carControl.orientationNED[1] / calibrated pose). Use --pitch-deg if the
column is already in degrees.

Required columns (header names, case-insensitive; aliases in parentheses):
  time (t)
  pitch
  v_ego (vEgo)
  gasPressed (gas_pressed, gas)
  enabled (longActive, long_active, active)

Optional columns:
  v_cruise (vCruise)          m/s, enables the set-speed fade when present
  a_target (aTarget)          printed only
  output (accel, longcontrol_output, actuators_accel)  printed only
  pose_valid (poseValid)      default 1
  standstill                  default 0; also inferred from v_ego ~ 0
  aEgo (a_ego)                needed with brakePressed and steeringAngleDeg to learn offset
  brakePressed (brake_pressed, brake)
  steeringAngleDeg (steering_angle_deg, steer)
  lead_present (leadPresent, leadOne_present, lead_status)
  lead_dRel (lead_drel, dRel, leadOne_dRel)
  radar_valid (radarValid)    default 1; 0 = stale radar, FF ramps to 0

If aEgo / brakePressed / steeringAngleDeg are missing, offset learning is skipped.
If lead columns are missing, the lead gate is off unless radar_valid is 0.

Examples:
  python3 tools/ram_hd/grade_ff_replay.py drive.csv
  python3 tools/ram_hd/grade_ff_replay.py --pitch-deg drive.csv
  python3 tools/ram_hd/grade_ff_replay.py --csv drive.csv --out ff.csv
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
for p in (REPO_ROOT, REPO_ROOT / "opendbc_repo"):
  s = str(p)
  if s not in sys.path:
    sys.path.insert(0, s)

from openpilot.sunnypilot.selfdrive.controls.lib.grade_ff import (  # noqa: E402
  DT_DEFAULT, GradeFF, close_lead_gate,
)

ALIASES = {
  "time": ("time", "t", "timestamp"),
  "pitch": ("pitch", "pitch_rad", "pitch_deg"),
  "v_ego": ("v_ego", "vego", "vEgo"),
  "v_cruise": ("v_cruise", "vcruise", "vCruise"),
  "a_target": ("a_target", "atarget", "aTarget"),
  "output": ("output", "accel", "longcontrol_output", "actuators_accel", "long_output"),
  "gas": ("gaspressed", "gas_pressed", "gas", "gasPressed"),
  "enabled": ("enabled", "longactive", "long_active", "active", "longActive"),
  "pose_valid": ("pose_valid", "posevalid", "poseValid"),
  "standstill": ("standstill",),
  "a_ego": ("aego", "a_ego", "aEgo"),
  "brake": ("brakepressed", "brake_pressed", "brake", "brakePressed"),
  "steer": ("steeringangledeg", "steering_angle_deg", "steer", "steeringAngleDeg"),
  "lead_present": ("lead_present", "leadpresent", "leadone_present", "lead_status", "leadOne_present"),
  "lead_drel": ("lead_drel", "leaddrel", "drel", "leadone_drel", "lead_dRel", "leadOne_dRel"),
  "radar_valid": ("radar_valid", "radarvalid", "radarValid"),
}


def _norm(name: str) -> str:
  return name.strip().lower().replace(" ", "_")


def _pick(header_map: dict[str, str], key: str) -> str | None:
  for alias in ALIASES[key]:
    n = _norm(alias)
    if n in header_map:
      return header_map[n]
  return None


def _as_bool(val: str) -> bool:
  s = str(val).strip().lower()
  if s in ("1", "true", "t", "yes", "y"):
    return True
  if s in ("0", "false", "f", "no", "n", ""):
    return False
  try:
    return float(s) != 0.0
  except ValueError:
    return False


def _as_float(val: str, default: float = float("nan")) -> float:
  try:
    return float(val)
  except (TypeError, ValueError):
    return default


def load_rows(path: Path) -> tuple[list[str], list[dict[str, str]]]:
  text = path.read_text()
  sample = text[:4096]
  try:
    dialect = csv.Sniffer().sniff(sample, delimiters=",\t ")
  except csv.Error:
    dialect = csv.excel
  first = text.splitlines()[0] if text.splitlines() else ""
  if "," in first:
    dialect = csv.excel
  elif "\t" in first:
    dialect = csv.excel_tab

  reader = csv.DictReader(text.splitlines(), dialect=dialect)
  if reader.fieldnames is None:
    raise SystemExit(f"{path}: no header row")
  rows = list(reader)
  return list(reader.fieldnames), rows


def replay(rows: list[dict[str, str]], fieldnames: list[str], pitch_deg: bool) -> list[dict[str, float | int | str]]:
  header_map = {_norm(h): h for h in fieldnames}
  col_time = _pick(header_map, "time")
  col_pitch = _pick(header_map, "pitch")
  col_v = _pick(header_map, "v_ego")
  col_vc = _pick(header_map, "v_cruise")
  col_at = _pick(header_map, "a_target")
  col_out = _pick(header_map, "output")
  col_gas = _pick(header_map, "gas")
  col_en = _pick(header_map, "enabled")
  col_pose = _pick(header_map, "pose_valid")
  col_stand = _pick(header_map, "standstill")
  col_aego = _pick(header_map, "a_ego")
  col_brake = _pick(header_map, "brake")
  col_steer = _pick(header_map, "steer")
  col_lead = _pick(header_map, "lead_present")
  col_drel = _pick(header_map, "lead_drel")
  col_radar = _pick(header_map, "radar_valid")

  missing = [name for name, col in (("time", col_time), ("pitch", col_pitch), ("v_ego", col_v),
                                    ("gasPressed", col_gas), ("enabled", col_en)) if col is None]
  if missing:
    raise SystemExit("missing required columns: " + ", ".join(missing) +
                     f"\nfound: {', '.join(fieldnames)}")

  can_learn = col_aego is not None and col_brake is not None and col_steer is not None
  grade = GradeFF(dt=DT_DEFAULT)
  out_rows: list[dict[str, float | int | str]] = []
  t_prev = None
  for i, row in enumerate(rows):
    t = _as_float(row[col_time])
    pitch = _as_float(row[col_pitch])
    if pitch_deg:
      pitch = math.radians(pitch)
    v_ego = _as_float(row[col_v], 0.0)
    gas = _as_bool(row[col_gas])
    enabled = _as_bool(row[col_en])
    pose_valid = True if col_pose is None else _as_bool(row[col_pose])
    standstill = False if col_stand is None else _as_bool(row[col_stand])
    if v_ego < 0.3:
      standstill = True
    v_cruise = _as_float(row[col_vc]) if col_vc else None
    if v_cruise is not None and not math.isfinite(v_cruise):
      v_cruise = None

    a_ego = _as_float(row[col_aego]) if can_learn else None
    brake = _as_bool(row[col_brake]) if can_learn else False
    steer = _as_float(row[col_steer]) if can_learn else None
    radar_ok = True if col_radar is None else _as_bool(row[col_radar])
    lead_present = _as_bool(row[col_lead]) if col_lead else False
    lead_drel = _as_float(row[col_drel], float("inf")) if col_drel else float("inf")
    lead_gate = (not radar_ok) or close_lead_gate(lead_present, lead_drel, v_ego)

    if t_prev is None or not math.isfinite(t) or not math.isfinite(t_prev):
      dt = DT_DEFAULT
    else:
      dt = max(1e-4, t - t_prev)
    t_prev = t
    grade.set_dt(dt)

    a_ff = grade.update(pitch if math.isfinite(pitch) else None,
                        active=enabled, gas_pressed=gas, v_ego=v_ego,
                        standstill=standstill, pose_valid=pose_valid and math.isfinite(pitch),
                        disengage=not enabled, a_ego=a_ego, brake_pressed=brake,
                        steering_angle_deg=steer, v_cruise=v_cruise,
                        lead_gate=lead_gate, radar_ok=radar_ok)
    rec = {
      "i": i,
      "time": t,
      "pitch_rad": pitch,
      "pitch_deg": math.degrees(pitch) if math.isfinite(pitch) else float("nan"),
      "pitch_corr_deg": math.degrees(grade.last_pitch_corr),
      "offset_deg": grade.offset_deg,
      "pitch_filt_rad": grade.pitch_filter.x,
      "v_ego": v_ego,
      "v_cruise": v_cruise if v_cruise is not None else float("nan"),
      "a_target": _as_float(row[col_at]) if col_at else float("nan"),
      "output": _as_float(row[col_out]) if col_out else float("nan"),
      "gasPressed": int(gas),
      "enabled": int(enabled),
      "gate": grade.last_gate,
      "a_grade": a_ff,
    }
    if col_out:
      rec["output_plus_grade"] = rec["output"] + a_ff if math.isfinite(rec["output"]) else float("nan")
    out_rows.append(rec)
  return out_rows


def print_rows(rows: list[dict]) -> None:
  cols = ["time", "pitch_deg", "offset_deg", "pitch_corr_deg", "v_ego", "v_cruise",
          "a_target", "output", "gasPressed", "enabled", "gate", "a_grade"]
  if rows and "output_plus_grade" in rows[0]:
    cols.append("output_plus_grade")
  print(",".join(cols))
  for r in rows:
    vals = []
    for c in cols:
      v = r[c]
      if isinstance(v, float):
        vals.append(f"{v:.6g}" if math.isfinite(v) else "")
      else:
        vals.append(str(v))
    print(",".join(vals))


def main() -> None:
  ap = argparse.ArgumentParser(description="Replay Ram HD uphill grade feedforward on a CSV.")
  ap.add_argument("csv", nargs="?", help="CSV/TSV path (or use --csv)")
  ap.add_argument("--csv", dest="csv_opt", help="CSV/TSV path")
  ap.add_argument("--pitch-deg", action="store_true", help="pitch column is in degrees (default: radians)")
  ap.add_argument("--out", help="write CSV here instead of stdout")
  args = ap.parse_args()
  path = args.csv_opt or args.csv
  if not path:
    ap.error("pass a CSV path")
  fieldnames, rows = load_rows(Path(path))
  result = replay(rows, fieldnames, pitch_deg=args.pitch_deg)
  if args.out:
    cols = list(result[0].keys()) if result else ["time", "a_grade"]
    with open(args.out, "w", newline="") as f:
      w = csv.DictWriter(f, fieldnames=cols)
      w.writeheader()
      w.writerows(result)
    print(f"wrote {len(result)} rows to {args.out}", file=sys.stderr)
  else:
    print_rows(result)


if __name__ == "__main__":
  main()
