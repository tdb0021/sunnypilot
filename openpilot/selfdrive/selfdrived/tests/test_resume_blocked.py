from opendbc.car.structs import car
from openpilot.selfdrive.selfdrived.selfdrived import get_res_sets_speed, resume_blocked

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
V_CRUISE_UNSET = 255


def _cs(btn, pressed=False, v_cruise=V_CRUISE_UNSET):
  return car.CarState(vCruise=float(v_cruise), buttonEvents=[ButtonEvent(type=btn, pressed=pressed)])


RAM_HD_LONG = {"brand": "chrysler", "carFingerprint": "RAM_HD_5TH_GEN", "openpilotLongitudinalControl": True, "pcmCruise": False}
HONDA = {"brand": "honda", "carFingerprint": "HONDA_CIVIC_BOSCH", "openpilotLongitudinalControl": True, "pcmCruise": False}
HYUNDAI = {"brand": "hyundai", "carFingerprint": "HYUNDAI_SONATA", "openpilotLongitudinalControl": True, "pcmCruise": False}


class TestResumeBlocked:
  def test_res_sets_speed_gate(self):
    assert get_res_sets_speed(car.CarParams(**RAM_HD_LONG))
    # Ram HD on stock long, other Chrysler, other brands: not gated
    for kw in ({**RAM_HD_LONG, "openpilotLongitudinalControl": False, "pcmCruise": True},
               {**RAM_HD_LONG, "carFingerprint": "RAM_1500_5TH_GEN"},
               {**RAM_HD_LONG, "carFingerprint": "CHRYSLER_PACIFICA_2018"},
               HONDA,
               HYUNDAI,
               {**RAM_HD_LONG, "brand": "toyota"}):
      assert not get_res_sets_speed(car.CarParams(**kw)), kw

  def test_ram_hd_long_res_not_blocked(self):
    CP = car.CarParams(**RAM_HD_LONG)
    gate = get_res_sets_speed(CP)
    for btn in (ButtonType.accelCruise, ButtonType.resumeCruise):
      for pressed in (True, False):
        assert not resume_blocked(CP, _cs(btn, pressed), gate)

  def test_other_non_pcm_cars_still_blocked(self):
    for kw in ({**RAM_HD_LONG, "carFingerprint": "RAM_1500_5TH_GEN"},
               HONDA,
               HYUNDAI):
      CP = car.CarParams(**kw)
      gate = get_res_sets_speed(CP)
      for btn in (ButtonType.accelCruise, ButtonType.resumeCruise):
        for pressed in (True, False):
          assert resume_blocked(CP, _cs(btn, pressed), gate), (kw, btn, pressed)
      # SET, a saved speed, or no button: never blocked (unchanged)
      assert not resume_blocked(CP, _cs(ButtonType.decelCruise), gate)
      assert not resume_blocked(CP, _cs(ButtonType.accelCruise, v_cruise=97), gate)
      assert not resume_blocked(CP, car.CarState(vCruise=float(V_CRUISE_UNSET)), gate)

  def test_pcm_cruise_never_blocked(self):
    CP = car.CarParams(brand="toyota", carFingerprint="TOYOTA_RAV4", pcmCruise=True)
    assert not resume_blocked(CP, _cs(ButtonType.accelCruise), get_res_sets_speed(CP))
