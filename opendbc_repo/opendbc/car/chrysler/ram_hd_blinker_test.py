"""TEMP TEST: parked Ram HD one-shot 0x318 blinker trigger.

card stays the only sendcan publisher. A trigger file is consumed on read so a
stale request cannot repeat. Payload bytes 1-7 and the upper bits of byte 0 come
from the latest live bus-0 STEERING_LEVERS frame.
"""
from __future__ import annotations

import os

TRIGGER_PATH = "/tmp/ram_hd_blinker_test"
STEERING_LEVERS_ADDR = 0x318
STEERING_LEVERS_BUS = 0
STEERING_LEVERS_LEN = 8
MAX_FRAMES = 3
STALE_NS = 500_000_000  # 0.5 s; SCCM broadcasts 0x318 at ~10 Hz
MAX_SPEED = 0.5  # m/s


def parse_trigger(raw: str) -> tuple[str, int] | None:
  text = raw.strip().lower().replace(",", " ").replace(":", " ")
  if not text:
    return None
  parts = text.split()
  side = parts[0]
  if side not in ("left", "right"):
    return None
  count = 1
  if len(parts) > 1:
    try:
      count = int(parts[1])
    except ValueError:
      return None
  if count < 1:
    return None
  return side, min(count, MAX_FRAMES)


def consume_trigger(path: str = TRIGGER_PATH) -> tuple[str, int] | None:
  """Read and immediately delete the trigger file. Invalid contents are discarded."""
  try:
    with open(path, encoding="utf-8") as f:
      raw = f.read()
  except FileNotFoundError:
    return None
  except OSError:
    return None
  try:
    os.remove(path)
  except OSError:
    pass
  return parse_trigger(raw)


def discard_trigger(path: str = TRIGGER_PATH) -> None:
  try:
    os.remove(path)
  except OSError:
    pass


def capture_steering_levers(can_packets) -> tuple[bytes, int] | None:
  """Latest 8-byte bus-0 0x318 frame from this CI.update batch, if any."""
  found = None
  for nanos, frames in can_packets:
    for address, dat, src in frames:
      if address == STEERING_LEVERS_ADDR and src == STEERING_LEVERS_BUS and len(dat) == STEERING_LEVERS_LEN:
        found = (bytes(dat), int(nanos))
  return found


def blinker_payload(live: bytes, side: str) -> bytes:
  if len(live) != STEERING_LEVERS_LEN:
    raise ValueError("STEERING_LEVERS frame must be 8 bytes")
  dat = bytearray(live)
  dat[0] = (dat[0] & ~0x03) | (0x01 if side == "left" else 0x02)
  return bytes(dat)


def live_blinker_bits(live: bytes | None) -> int:
  if live is None or len(live) != STEERING_LEVERS_LEN:
    return 0
  return live[0] & 0x03


def frame_fresh(dat: bytes | None, nanos: int, now_nanos: int) -> bool:
  if dat is None or len(dat) != STEERING_LEVERS_LEN or nanos <= 0:
    return False
  return 0 <= (now_nanos - nanos) <= STALE_NS


def parked(CS) -> bool:
  return bool(CS.out.standstill) or CS.out.vEgo < MAX_SPEED


def gates_ok(CS, live: bytes | None, nanos: int, now_nanos: int) -> bool:
  if not parked(CS):
    return False
  if CS.out.leftBlinker or CS.out.rightBlinker:
    return False
  if live_blinker_bits(live) != 0:
    return False
  return frame_fresh(live, nanos, now_nanos)
