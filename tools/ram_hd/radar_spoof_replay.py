#!/usr/bin/env python3
"""Replay Ram HD radar-spoof frame patching offline.

Reads either:
  * an rlog / qlog (capnp Event stream, optionally zstd/bz2), or
  * a CSV of CAN frames with columns time,bus,addr,dat (dat hex)

and writes the bus-2 frames this branch would send for ESP_1 0x140, ESP_2 0x10C,
ESP_8 0x11C and ECM_2 0x120, using the latest bus-2 DAS_3 / DAS_4.

Examples:
  python3 tools/ram_hd/radar_spoof_replay.py drive.rlog.zst
  python3 tools/ram_hd/radar_spoof_replay.py frames.csv --csv-out patched.csv
"""
from __future__ import annotations

import argparse
import csv
import io
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
for p in (REPO_ROOT, REPO_ROOT / "opendbc_repo"):
  s = str(p)
  if s not in sys.path:
    sys.path.insert(0, s)

from opendbc.car.chrysler.ram_hd_radar_spoof import (  # noqa: E402
  DAS_3_ADDR, DAS_4_ADDR, SPOOF_BUS0_ADDRS, SpoofMemory, mirror_frames, parse_das3, parse_das4,
)


def _open_log(path: Path):
  raw = path.read_bytes()
  if path.suffix == ".zst" or raw[:4] == b"\x28\xb5\x2f\xfd":
    import zstandard
    # Comma rlogs omit the zstd content size, so decompress() cannot size the output.
    raw = zstandard.ZstdDecompressor().stream_reader(io.BytesIO(raw)).read()
  elif path.suffix == ".bz2" or raw[:3] == b"BZh":
    import bz2
    raw = bz2.decompress(raw)
  return raw


def iter_rlog(path: Path):
  import capnp
  from openpilot.cereal import log
  raw = _open_log(path)
  for evt in log.Event.read_multiple_bytes(raw):
    if evt.which() != "can":
      continue
    t = evt.logMonoTime / 1e9
    for msg in evt.can:
      yield t, int(msg.src), int(msg.address), bytes(msg.dat)


def iter_csv(path: Path):
  with path.open() as f:
    reader = csv.DictReader(f)
    for row in reader:
      keys = {k.lower(): k for k in row}
      t = float(row[keys.get("time", keys.get("t", "time"))])
      bus = int(row[keys.get("bus", keys.get("src", "bus"))], 0)
      addr = int(row[keys.get("addr", keys.get("address", "addr"))], 0)
      dat = bytes.fromhex(row[keys.get("dat", keys.get("data", "dat"))].replace(" ", ""))
      yield t, bus, addr, dat


def replay(frames):
  mem = SpoofMemory()
  das3 = None
  das4 = None
  out = []
  pending = []
  last_t = None
  for t, bus, addr, dat in frames:
    if last_t is None:
      last_t = t
    # emit copies for the previous timestamp batch when time advances
    if t != last_t and pending:
      das3_state = parse_das3(das3)
      for send in mirror_frames(pending, das3_state, mem):
        out.append((last_t, send[2], send[0], send[1], das4))
      pending = []
      last_t = t
    src = bus % 128
    if src == 2 and addr == DAS_3_ADDR:
      das3 = dat
    elif src == 2 and addr == DAS_4_ADDR:
      das4 = dat
    elif src == 0 and addr in SPOOF_BUS0_ADDRS and bus < 128:
      pending.append((addr, dat))
  if pending:
    das3_state = parse_das3(das3)
    for send in mirror_frames(pending, das3_state, mem):
      out.append((last_t, send[2], send[0], send[1], das4))
  return out


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("path", type=Path)
  parser.add_argument("--csv-out", type=Path, default=None)
  args = parser.parse_args()

  if args.path.suffix.lower() == ".csv":
    frames = iter_csv(args.path)
  else:
    frames = iter_rlog(args.path)

  rows = replay(frames)
  writer = None
  out_f = None
  if args.csv_out:
    out_f = args.csv_out.open("w", newline="")
    writer = csv.writer(out_f)
    writer.writerow(["time", "bus", "addr", "dat", "das4_acc_state", "das4_lead_byte"])

  for t, bus, addr, dat, das4 in rows:
    state = ""
    lead = ""
    parsed = parse_das4(das4) if das4 else None
    if parsed is not None:
      state = parsed.acc_state
      lead = parsed.lead_byte
    line = f"{t:.6f} bus={bus} addr=0x{addr:03X} dat={dat.hex()}"
    if parsed is not None:
      line += f" das4_state={state} lead={lead}"
    print(line)
    if writer:
      writer.writerow([f"{t:.6f}", bus, f"0x{addr:03X}", dat.hex(), state, lead])
  if out_f:
    out_f.close()


if __name__ == "__main__":
  main()
