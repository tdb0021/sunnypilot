"""Ram HD automatic turn-signal TX helpers.

One STEERING_LEVERS (0x318) frame per pulse, copied from the latest live bus-0
frame so bytes 1-7 and the unused bits of byte 0 stay intact. card is the only
sendcan publisher.
"""
from __future__ import annotations

STEERING_LEVERS_ADDR = 0x318
STEERING_LEVERS_BUS = 0
STEERING_LEVERS_LEN = 8
STALE_NS = 500_000_000  # 0.5 s; SCCM broadcasts 0x318 at ~10 Hz

# Parked captures: one pulse runs 3 blinks and the 3rd OFF / 0x2fa clear lands
# at ~2.08-2.09 s. Pulse 2 waits until that cycle has finished so the BCM timer
# is not restarted mid-blink. 2.15 s sits in the requested 2.10-2.20 s window.
PULSE2_DELAY_S = 2.15
PULSE2_MIN_S = 2.05
MAX_PULSES = 2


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


def tx_gates_ok(live: bytes | None, nanos: int, now_nanos: int, brake_pressed: bool) -> bool:
  if brake_pressed:
    return False
  if live_blinker_bits(live) != 0:
    return False
  return frame_fresh(live, nanos, now_nanos)


class RamHdAutoBlinker:
  """Two single-frame left pulses for one auto-confirmed lane change."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.pulses_sent = 0
    self.pulse1_nanos = 0
    self.sequence_active = False

  def update(self, request: bool, live: bytes | None, nanos: int, now_nanos: int,
             brake_pressed: bool) -> list[tuple[int, bytes, int]]:
    """Return at most one 0x318 frame this control cycle."""
    if not request:
      self.reset()
      return []

    if not self.sequence_active:
      self.sequence_active = True
      self.pulses_sent = 0
      self.pulse1_nanos = 0

    if self.pulses_sent >= MAX_PULSES:
      return []

    if not tx_gates_ok(live, nanos, now_nanos, brake_pressed):
      # Keep the sequence alive so a later fresh frame can still fire, unless
      # the stalk is now in use: that ends automatic TX for this lane change.
      if live_blinker_bits(live) != 0:
        self.pulses_sent = MAX_PULSES
      return []

    if self.pulses_sent == 0:
      self.pulses_sent = 1
      self.pulse1_nanos = now_nanos
      return [(STEERING_LEVERS_ADDR, blinker_payload(live, "left"), STEERING_LEVERS_BUS)]

    elapsed_s = (now_nanos - self.pulse1_nanos) / 1e9
    if elapsed_s < PULSE2_DELAY_S:
      return []

    self.pulses_sent = 2
    return [(STEERING_LEVERS_ADDR, blinker_payload(live, "left"), STEERING_LEVERS_BUS)]
