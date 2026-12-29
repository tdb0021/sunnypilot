"""Ram HD parking-lot steering torque test.

The stock Ram HD STEER_MAX is 361. This helper lets the owner raise that
command ceiling one count at a time, up to 450, and hold a left/right command
at the current ceiling. Normal steering still maps against 361, so raising the
ceiling does not rescale lane-keep.

UI and card share two files under /tmp. No Params keys are added.
"""
from __future__ import annotations

import json
import os
import tempfile
from typing import Any

BASE_LIMIT = 361
CEILING = 450
MAX_SPEED_MS = 20.0 * 0.44704  # 20 mph

def cmd_path() -> str:
  return os.environ.get("RAM_HD_TORQUE_TEST_CMD", "/tmp/ram_hd_torque_test_cmd.json")


def status_path() -> str:
  return os.environ.get("RAM_HD_TORQUE_TEST_STATUS", "/tmp/ram_hd_torque_test_status.json")


def _atomic_write(path: str, payload: dict[str, Any]) -> None:
  directory = os.path.dirname(path) or "."
  fd, tmp = tempfile.mkstemp(prefix=".ram_hd_torque_", dir=directory)
  try:
    with os.fdopen(fd, "w") as f:
      json.dump(payload, f)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
  except Exception:
    try:
      os.unlink(tmp)
    except OSError:
      pass
    raise


def _read_json(path: str) -> dict[str, Any]:
  try:
    with open(path) as f:
      data = json.load(f)
    return data if isinstance(data, dict) else {}
  except (OSError, json.JSONDecodeError, TypeError, ValueError):
    return {}


def map_normal_torque(normalized_torque: float, base_limit: int = BASE_LIMIT) -> int:
  """Map the lateral controller's -1..1 request onto the stock 361 scale."""
  return int(round(float(normalized_torque) * base_limit))


def clamp_limit(limit: int) -> int:
  return max(BASE_LIMIT, min(CEILING, int(limit)))


class RamHdTorqueTest:
  """Card-side state: limit, hold-to-steer, fault latch, IPC."""

  def __init__(self, cmd_path: str | None = None, status_path: str | None = None):
    self.cmd_path = cmd_path or globals()["cmd_path"]()
    self.status_path = status_path or globals()["status_path"]()
    self.limit = BASE_LIMIT
    self.fault_limit: int | None = None
    self.hold = 0
    self._up_seen = 0
    self._down_seen = 0
    self._override = False
    self.reset(write=True)

  def reset(self, write: bool = True) -> None:
    """Car start: ceiling back to 361, no fault, no hold."""
    self.limit = BASE_LIMIT
    self.fault_limit = None
    self.hold = 0
    self._override = False
    cmd = _read_json(self.cmd_path)
    self._up_seen = int(cmd.get("up", 0) or 0)
    self._down_seen = int(cmd.get("down", 0) or 0)
    if write:
      self.write_status(applied=0, lat_active=False, v_ego=0.0)

  def step_up(self) -> int:
    if self.fault_limit is None:
      self.limit = clamp_limit(self.limit + 1)
    return self.limit

  def step_down(self) -> int:
    if self.fault_limit is None:
      self.limit = clamp_limit(self.limit - 1)
    return self.limit

  def note_fault(self) -> None:
    if self.fault_limit is None:
      self.fault_limit = self.limit
    self.hold = 0
    self._override = True

  def poll_ui(self) -> None:
    cmd = _read_json(self.cmd_path)
    up = int(cmd.get("up", 0) or 0)
    down = int(cmd.get("down", 0) or 0)
    # UI process restart zeros the counters. Resync without stepping the limit.
    if up < self._up_seen:
      self._up_seen = up
    if down < self._down_seen:
      self._down_seen = down
    while self._up_seen < up:
      self.step_up()
      self._up_seen += 1
    while self._down_seen < down:
      self.step_down()
      self._down_seen += 1
    hold = int(cmd.get("hold", 0) or 0)
    self.hold = hold if hold in (-1, 0, 1) else 0

  def low_speed(self, v_ego: float) -> bool:
    return float(v_ego) < MAX_SPEED_MS

  def steer_target(self, mapped_torque: int, lat_active: bool, v_ego: float,
                   faulted: bool, apply_torque_last: int) -> int:
    """Return the unsaturated steer target for this frame.

    Hold-to-steer asks for +/- current limit. Release, a fault, high speed, or
    a lateral disengage asks for 0 until the ramped command is back at 0, then
    normal lane-keep resumes. The carcontroller still applies the existing
    rate and measured-torque limits.
    """
    if faulted:
      self.note_fault()
      return 0

    hold_ok = (self.hold != 0 and lat_active and self.low_speed(v_ego) and
               self.fault_limit is None)
    if hold_ok:
      self._override = True
      return int(self.hold * self.limit)

    if self._override:
      if apply_torque_last != 0:
        return 0
      self._override = False

    return int(mapped_torque)

  def write_status(self, applied: int, lat_active: bool, v_ego: float) -> None:
    _atomic_write(self.status_path, {
      "limit": self.limit,
      "fault_limit": self.fault_limit,
      "applied": int(applied),
      "hold": self.hold,
      "lat_active": bool(lat_active),
      "speed_ok": self.low_speed(v_ego),
      "ceiling": CEILING,
      "base": BASE_LIMIT,
    })


class RamHdTorqueTestUi:
  """UI-side writer. Card remains the source of truth for the live limit."""

  def __init__(self, cmd_path: str | None = None, status_path: str | None = None):
    self.cmd_path = cmd_path or globals()["cmd_path"]()
    self.status_path = status_path or globals()["status_path"]()
    self.up = 0
    self.down = 0
    self.hold = 0
    self.reset()

  def reset(self) -> None:
    self.up = 0
    self.down = 0
    self.hold = 0
    self._write_cmd()

  def press_up(self) -> None:
    self.up += 1
    self._write_cmd()

  def press_down(self) -> None:
    self.down += 1
    self._write_cmd()

  def set_hold(self, hold: int) -> None:
    hold = hold if hold in (-1, 0, 1) else 0
    if hold != self.hold:
      self.hold = hold
      self._write_cmd()

  def read_status(self) -> dict[str, Any]:
    status = _read_json(self.status_path)
    if not status:
      return {
        "limit": BASE_LIMIT,
        "fault_limit": None,
        "applied": 0,
        "hold": 0,
        "lat_active": False,
        "speed_ok": True,
        "ceiling": CEILING,
        "base": BASE_LIMIT,
      }
    return status

  def _write_cmd(self) -> None:
    _atomic_write(self.cmd_path, {"up": self.up, "down": self.down, "hold": self.hold})
