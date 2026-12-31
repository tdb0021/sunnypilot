#!/usr/bin/env python3
import numpy as np

from opendbc.car import get_safety_config, scale_tire_stiffness_per_mass, structs
from opendbc.car.chrysler.carcontroller import CarController
from opendbc.car.chrysler.carstate import CarState
from opendbc.car.chrysler.radar_interface import RadarInterface
from opendbc.car.chrysler.ram_hd_blinker import capture_steering_levers
from opendbc.car.chrysler.ram_hd_radar_spoof import capture_frames, radar_enabled
from opendbc.car.chrysler.wp_board import capture_trans_gear, capture_wp_board
from opendbc.car.chrysler.values import CAR, CUSW_CARS, RAM_HD, RAM_DT, RAM_CARS, CarControllerParams, ChryslerFlags, ChryslerSafetyFlags
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.sunnypilot.car.chrysler.values_ext import ChryslerFlagsSP, ChryslerSafetyFlagsSP


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  DRIVABLE_GEARS = (structs.CarState.GearShifter.low,)

  def update(self, can_packets):
    # Keep the raw 0x318 bytes. CANParser only exposes the two named signals.
    if self.CP.carFingerprint in RAM_HD:
      captured = capture_steering_levers(can_packets)
      if captured is not None:
        self.CS.steering_levers_dat, self.CS.steering_levers_nanos = captured
      captured_wp = capture_wp_board(can_packets)
      if captured_wp is not None:
        self.CS.wp_board_dat, self.CS.wp_board_nanos = captured_wp
      captured_gear = capture_trans_gear(can_packets)
      if captured_gear is not None:
        self.CS.trans_gear_dat, self.CS.trans_gear_nanos = captured_gear
      bus0, das3, das4 = capture_frames(can_packets)
      self.CS.spoof_bus0_frames = bus0
      if das3 is not None:
        self.CS.spoof_das3_dat = das3
      if das4 is not None:
        self.CS.spoof_das4_dat = das4
    return super().update(can_packets)

  @staticmethod
  def get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed):
    p = CarControllerParams
    if CP.openpilotLongitudinalControl:
      # The PI output is capped at the old straight-line cap (720 Nm on 200 + 550 * accel, 0.945 m/s^2) at
      # every speed, so a higher planner accel only winds LongControl's integrator into that clip.
      # Launch: below 30 mph (13.4 m/s) the cap is raised to LAUNCH_ACCEL_MAX (1.4 m/s^2 to 6 m/s, fading
      # linearly to the line cap at 13.4 m/s), because the speed-based torque map needs far less than 720 Nm
      # there (192-358 Nm at the cap). Above 30 mph the line cap is unchanged. Braking min is unchanged.
      accel_max = (p.MAX_TORQUE_CMD - p.TORQUE_OFFSET) / p.TORQUE_FROM_ACCEL
      accel_max = max(accel_max, float(np.interp(current_speed, p.LAUNCH_ACCEL_BP, p.LAUNCH_ACCEL_MAX)))
      return p.ACCEL_MIN, accel_max
    return p.ACCEL_MIN, p.ACCEL_MAX

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "chrysler"

    # TODO: Chrysler CUSW in dashcam pending comma safety validation and a fix for LKAS fault on disengage
    ret.dashcamOnly = candidate in (RAM_HD | CUSW_CARS)

    # radar parsing needs some work, see https://github.com/commaai/openpilot/issues/26842
    ret.radarUnavailable = True # Bus.radar not in DBC[candidate][Bus.radar]
    # Ram HD experimental: DAS_4 byte 7 is the stock radar lead distance while ACC is engaged.
    if candidate == CAR.RAM_HD_5TH_GEN and radar_enabled(ret):
      ret.radarUnavailable = False
    ret.steerActuatorDelay = 0.1
    ret.steerLimitTimer = 0.4

    # safety config
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.chrysler)]
    if candidate in RAM_HD:
      ret.safetyConfigs[0].safetyParam |= ChryslerSafetyFlags.RAM_HD.value
    elif candidate in RAM_DT:
      ret.safetyConfigs[0].safetyParam |= ChryslerSafetyFlags.RAM_DT.value
    elif candidate in CUSW_CARS:
      ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.chryslerCusw)]

    CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
    if candidate not in RAM_CARS:
      # Newer FW versions standard on the following platforms, or flashed by a dealer onto older platforms have a higher minimum steering speed.
      new_eps_platform = candidate in (CAR.CHRYSLER_PACIFICA_2019_HYBRID, CAR.CHRYSLER_PACIFICA_2020, CAR.JEEP_GRAND_CHEROKEE_2019, CAR.DODGE_DURANGO)
      new_eps_firmware = any(fw.ecu == 'eps' and fw.fwVersion[:4] >= b"6841" for fw in car_fw)
      if new_eps_platform or new_eps_firmware:
        ret.flags |= ChryslerFlags.HIGHER_MIN_STEERING_SPEED.value

    # Chrysler
    if candidate in (CAR.CHRYSLER_PACIFICA_2018, CAR.CHRYSLER_PACIFICA_2018_HYBRID, CAR.CHRYSLER_PACIFICA_2019_HYBRID,
                     CAR.CHRYSLER_PACIFICA_2020, CAR.DODGE_DURANGO):
      ret.lateralTuning.init('pid')
      ret.lateralTuning.pid.kpBP, ret.lateralTuning.pid.kiBP = [[9., 20.], [9., 20.]]
      ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.15, 0.30], [0.03, 0.05]]
      ret.lateralTuning.pid.kf = 0.00006

    # Jeep
    elif candidate == CAR.JEEP_CHEROKEE_5TH_GEN:
      ret.steerActuatorDelay = 0.15

    elif candidate in (CAR.JEEP_GRAND_CHEROKEE, CAR.JEEP_GRAND_CHEROKEE_2019):
      ret.steerActuatorDelay = 0.2

      ret.lateralTuning.init('pid')
      ret.lateralTuning.pid.kpBP, ret.lateralTuning.pid.kiBP = [[9., 20.], [9., 20.]]
      ret.lateralTuning.pid.kpV, ret.lateralTuning.pid.kiV = [[0.15, 0.30], [0.03, 0.05]]
      ret.lateralTuning.pid.kf = 0.00006

    # Ram
    elif candidate == CAR.RAM_1500_5TH_GEN:
      ret.steerActuatorDelay = 0.2
      # Older EPS FW allow steer to zero
      if any(fw.ecu == 'eps' and b"68" < fw.fwVersion[:4] <= b"6831" for fw in car_fw):
        ret.minSteerSpeed = 0.

    elif candidate == CAR.RAM_HD_5TH_GEN:
      ret.steerActuatorDelay = 0.2

    else:
      raise ValueError(f"Unsupported car: {candidate}")

    if ret.flags & ChryslerFlags.HIGHER_MIN_STEERING_SPEED:
      # TODO: allow these cars to steer down to 13 m/s if already engaged.
      # TODO: Durango 2020 may be able to steer to zero once above 38 kph
      ret.minSteerSpeed = 17.5  # m/s 17 on the way up, 13 on the way down once engaged.

    ret.centerToFront = ret.wheelbase * 0.44
    if (0x62cc033 if candidate in CUSW_CARS else 0x2d0) in fingerprint[0]:
      ret.flags |= ChryslerFlags.HAS_BSM.value

    # Ram 1500 and Ram HD only. Off unless the alpha-long toggle is on.
    # Pacifica and Jeep are not included: their DASM sits on the bus we would
    # have to share, and this port has not been checked there.
    if candidate in RAM_CARS:
      ret.alphaLongitudinalAvailable = True
      if alpha_long:
        ret.openpilotLongitudinalControl = True
        ret.pcmCruise = False
        ret.safetyConfigs[0].safetyParam |= ChryslerSafetyFlags.LONG.value
        # 0.5 s is still a guess for Cummins turbo lag. The torque map is the speed-based fit in values.py
        # (TORQUE_BASE + TORQUE_GAIN * accel). ki is 0.3 so a speed error can add torque.
        # get_pid_accel_limits caps the PI output: the old 720 Nm straight line (0.945 m/s^2) above 30 mph,
        # raised below 30 mph by LAUNCH_ACCEL_MAX.
        # Stops are held by the friction brake request down to 0 (no low-speed handback). The stock
        # standstill bits are never sent.
        ret.longitudinalActuatorDelay = 0.5
        ret.longitudinalTuning.kiBP = [0.]
        ret.longitudinalTuning.kiV = [0.3]

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    if candidate == CAR.RAM_1500_5TH_GEN:
      if stock_cp.minSteerSpeed != 0.:
        stock_cp.minSteerSpeed = 0.5
      stock_cp.minEnableSpeed = 14.5
      if any(fw.ecu == 'eps' and fw.fwVersion in (b"68273275AF", b"68273275AG", b"68312176AE", b"68312176AG",) for fw in car_fw):
        stock_cp.minEnableSpeed = 0.

    if candidate == CAR.RAM_HD_5TH_GEN:
      stock_cp.dashcamOnly = False

      if 0x23A not in fingerprint[0]:
        ret.flags |= ChryslerFlagsSP.RAM_HD_ALT_BUTTONS.value
        ret.safetyParam |= ChryslerSafetyFlagsSP.RAM_HD_ALT_BUTTONS
      # https://github.com/commaai/openpilot/issues/25389
      stock_cp.tireStiffnessFactor = 0.15
      stock_cp.tireStiffnessFrontPerMass, stock_cp.tireStiffnessRearPerMass = \
        scale_tire_stiffness_per_mass(stock_cp.wheelbase, stock_cp.centerToFront, stock_cp.tireStiffnessFactor)
      stock_cp.wheelbase = 3.79
      stock_cp.steerRatio = 19.

    if 0x4FF in fingerprint[0]:
      ret.flags |= ChryslerFlagsSP.NO_MIN_STEERING_SPEED.value
      stock_cp.minSteerSpeed = 0.

    if stock_cp.openpilotLongitudinalControl:
      # The 1500's stock-ACC engage speed (14.5 m/s, or 0 on some EPS fw) does not apply
      # when openpilot owns gas and brake. Lateral min-steer-speed is unchanged.
      stock_cp.minEnableSpeed = -1.

    ret.intelligentCruiseButtonManagementAvailable = True

    return ret
