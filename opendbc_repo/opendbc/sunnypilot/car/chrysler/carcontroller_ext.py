from opendbc.car import structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.chrysler.values import RAM_DT, RAM_HD
from opendbc.car.chrysler.wp_board import (
  board_allows_steer, board_compatible, engaged_forward_gear, fallback_lkas_control_bit,
  in_forward_shifter, parse_wp_board,
)
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP

GearShifter = structs.CarState.GearShifter


class CarControllerExt:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

  def get_lkas_control_bit(self, CS: CarStateBase, CC: structs.CarControl, lkas_control_bit: bool,
                           CC_SP: structs.CarControlSP | None = None, now_nanos: int = 0) -> bool:
    del CC_SP  # request uses CC_SP in CarController; gating only needs CC.latActive
    if self.CP_SP.flags & ChryslerFlagsSP.NO_MIN_STEERING_SPEED:
      if self.CP.carFingerprint in RAM_HD:
        lkas_control_bit = self._ram_hd_wp_lkas_control_bit(CS, CC, lkas_control_bit, now_nanos)
      else:
        lkas_control_bit = CC.latActive
    elif self.CP.carFingerprint in RAM_DT:
      if self.CP.minEnableSpeed <= CS.out.vEgo <= self.CP.minEnableSpeed + 0.5:
        lkas_control_bit = True
      if self.CP.minEnableSpeed >= 14.5 and CS.out.gearShifter != GearShifter.drive:
        lkas_control_bit = False

    return lkas_control_bit

  def _ram_hd_wp_lkas_control_bit(self, CS, CC, prev: bool, now_nanos: int) -> bool:
    """Ram HD with a 0x4FF board: wait for spoof ready and an engaged forward gear."""
    in_drive = in_forward_shifter(CS.out.gearShifter, getattr(CS, "gear_state", None))
    if not in_drive:
      return False

    dat = getattr(CS, "wp_board_dat", None)
    nanos = getattr(CS, "wp_board_nanos", 0)
    if board_compatible(dat, nanos, now_nanos):
      if not CC.latActive:
        return False
      # Once steering is on, keep it on through ordinary upshifts while still in drive.
      if prev:
        return True
      if not engaged_forward_gear(getattr(CS, "trans_gear_dat", None),
                                  getattr(CS, "trans_gear_nanos", 0), now_nanos):
        return False
      _, state, forwarded_kph = parse_wp_board(dat)
      return board_allows_steer(state, forwarded_kph, CS.out.vEgo)

    # Compatible board missing, stale, or old firmware: do not newly enable at low speed.
    fallback = fallback_lkas_control_bit(CS.out.vEgo, prev)
    if fallback and not prev:
      return engaged_forward_gear(getattr(CS, "trans_gear_dat", None),
                                  getattr(CS, "trans_gear_nanos", 0), now_nanos)
    return fallback
