import itertools
import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized_class
from openpilot.cereal import log
from openpilot.selfdrive.car.cruise import VCruiseHelper, V_CRUISE_MIN, V_CRUISE_MAX, V_CRUISE_INITIAL, IMPERIAL_INCREMENT
from openpilot.cereal import custom
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type


def run_cruise_simulation(cruise, personality, t_end=20.):
  man = Maneuver(
    '',
    duration=t_end,
    initial_speed=max(cruise - 1., 0.0),
    lead_relevancy=True,
    initial_distance_lead=100,
    cruise_values=[cruise],
    prob_lead_values=[0.0],
    breakpoints=[0.],
    personality=personality,
  )
  valid, output = man.evaluate()
  assert valid
  return output[-1, 3]


@parameterized_class(("personality", "speed"), itertools.product(
                      log.LongitudinalPersonality.schema.enumerants, # personality
                      [5,35])) # speed
class TestCruiseSpeed(OpenpilotTestCase):
  personality: str
  speed: int

  def test_cruise_speed(self):
    print(f'Testing {self.speed} m/s')
    cruise_speed = float(self.speed)

    simulation_steady_state = run_cruise_simulation(cruise_speed, self.personality)
    self.assertAlmostEqual(simulation_steady_state, cruise_speed, delta=.01, msg=f'Did not reach {self.speed} m/s')


# TODO: test pcmCruise and pcmCruiseSpeed
@parameterized_class(('pcm_cruise', 'pcm_cruise_speed'), [(False, True)])
class TestVCruiseHelper(OpenpilotTestCase):
  pcm_cruise: bool
  pcm_cruise_speed: bool

  def setup_method(self):
    self.CP = car.CarParams(pcmCruise=self.pcm_cruise)
    self.CP_SP = custom.CarParamsSP(pcmCruiseSpeed=self.pcm_cruise_speed)
    self.v_cruise_helper = VCruiseHelper(self.CP, self.CP_SP)
    self.reset_cruise_speed_state()

  def reset_cruise_speed_state(self):
    # Two resets previous cruise speed
    for _ in range(2):
      self.v_cruise_helper.update_v_cruise(car.CarState(cruiseState={"available": False}), enabled=False, is_metric=False)

  def enable(self, v_ego):
    # Simulates user pressing set with a current speed
    self.v_cruise_helper.initialize_v_cruise(car.CarState(vEgo=v_ego), V_CRUISE_INITIAL)

  def test_adjust_speed(self):
    """
    Asserts speed changes on falling edges of buttons.
    """

    self.enable(V_CRUISE_INITIAL * CV.KPH_TO_MS)

    for btn in (ButtonType.accelCruise, ButtonType.decelCruise):
      for pressed in (True, False):
        CS = car.CarState(cruiseState={"available": True})
        CS.buttonEvents = [ButtonEvent(type=btn, pressed=pressed)]

        self.v_cruise_helper.update_v_cruise(CS, enabled=True, is_metric=False)
        assert pressed == (self.v_cruise_helper.v_cruise_kph == self.v_cruise_helper.v_cruise_kph_last)

  def test_rising_edge_enable(self):
    """
    Some car interfaces may enable on rising edge of a button,
    ensure we don't adjust speed if enabled changes mid-press.
    """

    # NOTE: enabled is always one frame behind the result from button press in controlsd
    for enabled, pressed in ((False, False),
                             (False, True),
                             (True, False)):
      CS = car.CarState(cruiseState={"available": True})
      CS.buttonEvents = [ButtonEvent(type=ButtonType.decelCruise, pressed=pressed)]
      self.v_cruise_helper.update_v_cruise(CS, enabled=enabled, is_metric=False)
      if pressed:
        self.enable(V_CRUISE_INITIAL * CV.KPH_TO_MS)

      # Expected diff on enabling. Speed should not change on falling edge of pressed
      assert (not pressed) == (self.v_cruise_helper.v_cruise_kph == self.v_cruise_helper.v_cruise_kph_last)

  def test_resume_in_standstill(self):
    """
    Asserts we don't increment set speed if user presses resume/accel to exit cruise standstill.
    """

    self.enable(0)

    for standstill in (True, False):
      for pressed in (True, False):
        CS = car.CarState(cruiseState={"available": True, "standstill": standstill})
        CS.buttonEvents = [ButtonEvent(type=ButtonType.accelCruise, pressed=pressed)]
        self.v_cruise_helper.update_v_cruise(CS, enabled=True, is_metric=False)

        # speed should only update if not at standstill and button falling edge
        should_equal = standstill or pressed
        assert should_equal == (self.v_cruise_helper.v_cruise_kph == self.v_cruise_helper.v_cruise_kph_last)

  def test_set_gas_pressed(self):
    """
    Asserts pressing set while enabled with gas pressed sets
    the speed to the maximum of vEgo and current cruise speed.
    """

    for v_ego in np.linspace(0, 100, 101):
      self.reset_cruise_speed_state()
      self.enable(V_CRUISE_INITIAL * CV.KPH_TO_MS)

      # first decrement speed, then perform gas pressed logic
      expected_v_cruise_kph = self.v_cruise_helper.v_cruise_kph - IMPERIAL_INCREMENT
      expected_v_cruise_kph = max(expected_v_cruise_kph, v_ego * CV.MS_TO_KPH)  # clip to min of vEgo
      expected_v_cruise_kph = float(np.clip(round(expected_v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX))

      CS = car.CarState(vEgo=float(v_ego), gasPressed=True, cruiseState={"available": True})
      CS.buttonEvents = [ButtonEvent(type=ButtonType.decelCruise, pressed=False)]
      self.v_cruise_helper.update_v_cruise(CS, enabled=True, is_metric=False)

      # TODO: fix skipping first run due to enabled on rising edge exception
      if v_ego == 0.0:
        continue
      assert expected_v_cruise_kph == self.v_cruise_helper.v_cruise_kph

  def test_initialize_v_cruise(self):
    """
    Asserts allowed cruise speeds on enabling with SET.
    """

    for v_ego in np.linspace(0, 100, 101):
      self.reset_cruise_speed_state()
      assert not self.v_cruise_helper.v_cruise_initialized

      self.enable(float(v_ego))
      assert V_CRUISE_INITIAL <= self.v_cruise_helper.v_cruise_kph <= V_CRUISE_MAX
      assert self.v_cruise_helper.v_cruise_initialized

  def _engage(self, CS):
    # card.py: update_v_cruise on the engaging frame (not yet enabled), then initialize_v_cruise with that CarState
    self.v_cruise_helper.update_v_cruise(CS, enabled=False, is_metric=False)
    self.v_cruise_helper.initialize_v_cruise(CS, V_CRUISE_INITIAL)

  def _release(self, btn, v_ego):
    CS = car.CarState(vEgo=float(v_ego), cruiseState={"available": True})
    CS.buttonEvents = [ButtonEvent(type=btn, pressed=False)]
    return CS

  def test_resume_without_saved_speed_sets_current_speed(self):
    """
    Asserts RES+ (accel) or resume with no saved set speed engages at the current speed exactly like SET,
    with the V_CRUISE_INITIAL (40 kph, 24.9 mph) floor. (Ram HD long allows this engage; see selfdrived resume_blocked.)
    """
    for v_ego_mph in (0., 5., 15., 24.8, 24.9, 30., 46.8, 63.1, 80.):
      v_ego = v_ego_mph * CV.MPH_TO_MS
      expected = int(round(np.clip(max(v_ego * CV.MS_TO_KPH, V_CRUISE_INITIAL), V_CRUISE_INITIAL, V_CRUISE_MAX)))
      results = {}
      for btn in (ButtonType.accelCruise, ButtonType.resumeCruise, ButtonType.decelCruise):
        self.reset_cruise_speed_state()
        self._engage(self._release(btn, v_ego))
        results[btn] = self.v_cruise_helper.v_cruise_kph
        assert self.v_cruise_helper.v_cruise_kph == expected
        assert self.v_cruise_helper.v_cruise_cluster_kph == expected
      assert results[ButtonType.accelCruise] == results[ButtonType.decelCruise]  # RES+ == SET
      if v_ego_mph < 24.9:
        assert self.v_cruise_helper.v_cruise_kph == V_CRUISE_INITIAL  # 40 kph = 24.9 mph floor

  def test_resume_with_saved_speed_resumes(self):
    """
    Asserts RES+ after a disengage (ACC main still on) resumes the saved set speed, not the current speed,
    and that turning ACC main off clears the saved speed (RES+ then sets the current speed).
    """
    self.reset_cruise_speed_state()
    self._engage(self._release(ButtonType.decelCruise, 60 * CV.MPH_TO_MS))  # SET at 60 mph
    saved = self.v_cruise_helper.v_cruise_kph
    assert saved == int(round(60 * CV.MPH_TO_KPH))

    # disengaged (brake/cancel) for a while with ACC main on: the saved speed is kept
    for _ in range(10):
      self.v_cruise_helper.update_v_cruise(car.CarState(vEgo=float(40 * CV.MPH_TO_MS), cruiseState={"available": True}),
                                           enabled=False, is_metric=False)
    assert self.v_cruise_helper.v_cruise_kph == saved

    self._engage(self._release(ButtonType.accelCruise, 40 * CV.MPH_TO_MS))  # RES+ at 40 mph
    assert self.v_cruise_helper.v_cruise_kph == saved

    # ACC main off clears it
    self.reset_cruise_speed_state()
    assert not self.v_cruise_helper.v_cruise_initialized
    self._engage(self._release(ButtonType.accelCruise, 40 * CV.MPH_TO_MS))
    assert self.v_cruise_helper.v_cruise_kph == int(round(40 * CV.MPH_TO_KPH))
