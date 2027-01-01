#!/usr/bin/env python3
"""RadarD.update must publish RadarState.LeadData with only schema fields."""
import sys
import types
import unittest
from types import SimpleNamespace

# radard imports messaging and Params at module load. This machine has no msgq build
# and the checked-in libparams is aarch64, so stub those imports and exercise the
# real RadarD.update path against the real cereal RadarState schema.
if "msgq" not in sys.modules:
  msgq = types.ModuleType("msgq")
  for name in (
    "fake_event_handle", "drain_sock_raw", "MultiplePublishersError", "IpcError",
    "Poller", "SubSocket", "PubSocket", "SocketEventHandle", "toggle_fake_events",
    "set_fake_prefix", "get_fake_prefix", "delete_fake_prefix", "wait_for_one_event",
  ):
    setattr(msgq, name, type(name, (), {}))
  sys.modules["msgq"] = msgq

if "openpilot.common.params" not in sys.modules:
  params_mod = types.ModuleType("openpilot.common.params")
  params_mod.Params = object
  sys.modules["openpilot.common.params"] = params_mod

from openpilot.cereal import log
from opendbc.car import structs
from opendbc.car.chrysler.values import CAR
from openpilot.selfdrive.controls.radard import RadarD, lead_data_for_capnp

TRACK_ID = 1


def _lead(x, prob=1.0, v=25.0):
  return SimpleNamespace(
    prob=prob,
    x=[x, x],
    y=[0.0, 0.0],
    v=[v, v],
    a=[0.0, 0.0],
    xStd=[1.0, 1.0],
    yStd=[1.0, 1.0],
    vStd=[1.0, 1.0],
  )


class _SM:
  def __init__(self, lead0, lead1, v_ego=25.0):
    self.seen = {"modelV2": True}
    self.recv_frame = {"carState": 1}
    self.logMonoTime = {"modelV2": 1}
    self._model = SimpleNamespace(
      velocity=SimpleNamespace(x=[v_ego]),
      leadsV3=[lead0, lead1],
    )
    self._cs = SimpleNamespace(vEgo=v_ego)

  def __getitem__(self, key):
    return self._model if key == "modelV2" else self._cs

  def all_checks(self):
    return True


def _radar(d_rel, v_rel, measured):
  rr = structs.RadarData()
  pt = structs.RadarData.RadarPoint()
  pt.trackId = TRACK_ID
  pt.dRel = d_rel
  pt.yRel = 0.0
  pt.vRel = v_rel
  try:
    pt.measured = measured
  except Exception:
    pt.deprecated.measured = measured
  rr.points = [pt]
  return rr


class TestRamHdRadarDSchema(unittest.TestCase):
  def _rd(self):
    cp = SimpleNamespace(carFingerprint=CAR.RAM_HD_5TH_GEN, brand="chrysler", radarUnavailable=False)
    cp_sp = SimpleNamespace(flags=0)
    return RadarD(cp, cp_sp)

  def _publish(self, rd, sm, rr):
    rd.update(sm, rr)
    raw = rd.radar_state.to_bytes()
    self.assertGreater(len(raw), 0)
    with log.RadarState.from_bytes(raw) as parsed:
      allowed = set(log.RadarState.LeadData.schema.fieldnames)
      for lead in (parsed.leadOne, parsed.leadTwo):
        self.assertTrue(set(lead.schema.fieldnames) <= allowed)
      return parsed.leadOne, parsed.leadTwo

  def test_sanitizer_drops_internal_keys(self):
    dirty = {"present": True, "dRel": 30.0, "vRel": -1.0, "vRelValid": False, "radar": True, "radarTrackId": 1}
    clean = lead_data_for_capnp(dirty)
    self.assertNotIn("vRelValid", clean)
    state = log.RadarState.new_message()
    state.leadOne = clean
    self.assertTrue(state.leadOne.present)
    self.assertGreater(len(state.to_bytes()), 0)

  def test_all_lead_paths_serialize(self):
    # Vision only.
    rd = self._rd()
    sm = _SM(_lead(40.0), _lead(80.0, prob=0.1))
    one, two = self._publish(rd, sm, structs.RadarData())
    self.assertTrue(one.present)
    self.assertFalse(one.radar)

    # Radar preferred, speed valid.
    rd = self._rd()
    sm = _SM(_lead(42.0), _lead(90.0, prob=0.1))
    one, _ = self._publish(rd, sm, _radar(40.0, -1.5, True))
    self.assertTrue(one.present)
    self.assertTrue(one.radar)

    # Blend band: radar between 21.3 and 24.5 after a far sample so the selector can blend.
    rd = self._rd()
    self._publish(rd, _SM(_lead(42.0), _lead(90.0, prob=0.1)), _radar(40.0, -1.2, True))
    one, _ = self._publish(rd, _SM(_lead(25.0), _lead(90.0, prob=0.1)), _radar(23.0, -1.2, True))
    self.assertTrue(one.present)

    # Warm-up after start: radar speed invalid, vision lead present.
    rd = self._rd()
    one, _ = self._publish(rd, _SM(_lead(42.0), _lead(90.0, prob=0.1)), _radar(40.0, 0.0, False))
    self.assertTrue(one.present)
    self.assertAlmostEqual(one.vRel, -0.0, delta=2.0)

    # Warm-up after a jump.
    rd = self._rd()
    self._publish(rd, _SM(_lead(42.0), _lead(90.0, prob=0.1)), _radar(40.0, -1.5, True))
    one, _ = self._publish(rd, _SM(_lead(34.0), _lead(90.0, prob=0.1)), _radar(30.0, 0.0, False))
    self.assertTrue(one.present)

    # Radar only.
    rd = self._rd()
    one, _ = self._publish(rd, _SM(_lead(42.0, prob=0.1), _lead(90.0, prob=0.1)), _radar(40.0, -1.4, True))
    self.assertTrue(one.present)
    self.assertTrue(one.radar)

    # leadTwo dropped when it is the same car, kept when it is farther.
    rd = self._rd()
    one, two = self._publish(rd, _SM(_lead(40.0), _lead(40.4)), structs.RadarData())
    self.assertTrue(one.present)
    self.assertFalse(two.present)
    rd = self._rd()
    one, two = self._publish(rd, _SM(_lead(40.0), _lead(70.0)), structs.RadarData())
    self.assertTrue(one.present)
    self.assertTrue(two.present)

    # Radar leadOne drops a far camera leadTwo and serializes. A leadTwo inside 21.3 m is kept.
    rd = self._rd()
    one, two = self._publish(rd, _SM(_lead(42.0), _lead(50.0)), _radar(40.0, -1.2, True))
    self.assertTrue(one.present)
    self.assertTrue(one.radar)
    self.assertFalse(two.present)
    rd = self._rd()
    one, two = self._publish(rd, _SM(_lead(42.0), _lead(18.0)), _radar(40.0, -1.2, True))
    self.assertTrue(one.present)
    self.assertTrue(one.radar)
    self.assertTrue(two.present)


if __name__ == "__main__":
  unittest.main()
