#!/usr/bin/env python3
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.chrysler.ram_hd_radar_spoof import (
  DAS_4_ADDR, DAS_4_HZ, TRACK_ID, LeadFilter, lead_drel, radar_enabled,
)
from opendbc.car.chrysler.values import CAR, DBC

RADAR_MSGS_C = list(range(0x2c2, 0x2d4+2, 2))  # c_ messages 706,...,724
RADAR_MSGS_D = list(range(0x2a2, 0x2b4+2, 2))  # d_ messages
LAST_MSG = max(RADAR_MSGS_C + RADAR_MSGS_D)
NUMBER_MSGS = len(RADAR_MSGS_C) + len(RADAR_MSGS_D)


def _create_radar_can_parser(car_fingerprint):
  if Bus.radar not in DBC[car_fingerprint]:
    return None

  msg_n = len(RADAR_MSGS_C)
  # list of [(signal name, message name or number), (...)]
  # [('RADAR_STATE', 1024),
  #  ('LONG_DIST', 1072),
  #  ('LONG_DIST', 1073),
  #  ('LONG_DIST', 1074),
  #  ('LONG_DIST', 1075),

  messages = list(zip(RADAR_MSGS_C +
                      RADAR_MSGS_D,
                      [20] * msg_n +  # 20Hz (0.05s)
                      [20] * msg_n, strict=True))  # 20Hz (0.05s)

  return CANParser(DBC[car_fingerprint][Bus.radar], messages, 1)


def _address_to_track(address):
  if address in RADAR_MSGS_C:
    return (address - RADAR_MSGS_C[0]) // 2
  if address in RADAR_MSGS_D:
    return (address - RADAR_MSGS_D[0]) // 2
  raise ValueError("radar received unexpected address %d" % address)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.ram_hd = radar_enabled(CP) and CP.carFingerprint == CAR.RAM_HD_5TH_GEN and not CP.radarUnavailable
    self.lead_filter = LeadFilter()
    self.radar_time = 0.0
    if self.ram_hd:
      # DAS_4 is on the DASM bus (panda bus 2), not a dedicated radar bus.
      self.rcp = CANParser(DBC[CP.carFingerprint][Bus.pt], [("DAS_4", DAS_4_HZ)], 2)
      self.trigger_msg = DAS_4_ADDR
    else:
      self.rcp = None if CP.radarUnavailable else _create_radar_can_parser(CP.carFingerprint)
      self.trigger_msg = LAST_MSG

  def _update(self, rcp, updated_messages):
    if self.ram_hd:
      return self._update_ram_hd(rcp)

    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    for ii in updated_messages:  # ii should be the message ID as a number
      cpt = rcp.vl[ii]
      trackId = _address_to_track(ii)

      if trackId not in self.pts:
        self.pts[trackId] = structs.RadarData.RadarPoint()
        self.pts[trackId].trackId = trackId

      if 'LONG_DIST' in cpt:  # c_* message
        self.pts[trackId].dRel = cpt['LONG_DIST']  # from front of car
        # our lat_dist is positive to the right in car's frame.
        # LAT_DIST is right-positive, yRel is left-positive
        self.pts[trackId].yRel = -cpt['LAT_DIST']  # in car frame's y axis, left is positive
      else:  # d_* message
        self.pts[trackId].vRel = cpt['REL_SPEED']

    # We want a list, not a dictionary. Filter out LONG_DIST==0 because that means it's not valid.
    ret.points = [x for x in self.pts.values() if x.dRel != 0]
    return ret

  def _update_ram_hd(self, rcp):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    acc_state = int(rcp.vl["DAS_4"]["ACC_STATE"])
    lead_byte = int(rcp.vl["DAS_4"]["SPEED_DIGITAL"])
    d_rel = lead_drel(lead_byte)
    self.radar_time += 1.0 / DAS_4_HZ

    if d_rel is None or acc_state != 4:
      self.pts.pop(TRACK_ID, None)
      self.lead_filter.reset()
      ret.points = []
      return ret

    if TRACK_ID not in self.pts:
      self.pts[TRACK_ID] = structs.RadarData.RadarPoint()
      self.pts[TRACK_ID].trackId = TRACK_ID
    pt = self.pts[TRACK_ID]
    pt.dRel = d_rel
    pt.yRel = 0.0
    estimate = self.lead_filter.update(self.radar_time, d_rel)
    # measured False during warm-up after track start or a jump. Fusion then uses vision when it has a lead.
    # The published vRel is only the radar-only conservative fallback, never the previous target's speed.
    speed_valid = estimate is not None
    pt.vRel = estimate if estimate is not None else self.lead_filter.conservative_vrel()
    # measured lives in the deprecated RadarPoint group on this release schema
    try:
      pt.measured = speed_valid
    except Exception:
      pt.deprecated.measured = speed_valid
    ret.points = [pt]
    return ret
