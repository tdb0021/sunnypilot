from enum import IntFlag
from dataclasses import dataclass, field

from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms, uds
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarHarness, CarDocs, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, p16

Ecu = CarParams.Ecu


class ChryslerSafetyFlags(IntFlag):
  RAM_DT = 1
  RAM_HD = 2
  # openpilot longitudinal. Off unless the alpha-long toggle is on, and the
  # panda only honors it in a non-release build (ALLOW_DEBUG).
  LONG = 4


class ChryslerFlags(IntFlag):
  # Detected flags
  HIGHER_MIN_STEERING_SPEED = 1
  HAS_BSM = 2  # blind spot monitoring


@dataclass
class ChryslerCarDocs(CarDocs):
  package: str = "Adaptive Cruise Control (ACC)"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.fca]))


@dataclass
class ChryslerPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.pt: 'chrysler_pacifica_2017_hybrid_generated',
    Bus.radar: 'chrysler_pacifica_2017_hybrid_private_fusion',
  })


@dataclass(frozen=True)
class ChryslerCarSpecs(CarSpecs):
  minSteerSpeed: float = 3.8  # m/s


class CAR(Platforms):
  # Chrysler
  CHRYSLER_PACIFICA_2018_HYBRID = ChryslerPlatformConfig(
    [ChryslerCarDocs("Chrysler Pacifica Hybrid 2017-18")],
    ChryslerCarSpecs(wheelbase=3.089, steerRatio=16.2),
  )
  CHRYSLER_PACIFICA_2019_HYBRID = ChryslerPlatformConfig(
    [ChryslerCarDocs("Chrysler Pacifica Hybrid 2019-25")],
    CHRYSLER_PACIFICA_2018_HYBRID.specs,
  )
  CHRYSLER_PACIFICA_2018 = ChryslerPlatformConfig(
    [ChryslerCarDocs("Chrysler Pacifica 2017-18")],
    CHRYSLER_PACIFICA_2018_HYBRID.specs,
  )
  CHRYSLER_PACIFICA_2020 = ChryslerPlatformConfig(
    [
      ChryslerCarDocs("Chrysler Pacifica 2019-20"),
      ChryslerCarDocs("Chrysler Pacifica 2021-23", package="All"),
    ],
    CHRYSLER_PACIFICA_2018_HYBRID.specs,
  )

  # Dodge
  DODGE_DURANGO = ChryslerPlatformConfig(
    [ChryslerCarDocs("Dodge Durango 2020-21")],
    CHRYSLER_PACIFICA_2018_HYBRID.specs,
  )

  # Jeep
  JEEP_CHEROKEE_5TH_GEN = ChryslerPlatformConfig(
    [ChryslerCarDocs("Jeep Cherokee 2019-23")],
    ChryslerCarSpecs(wheelbase=2.70, steerRatio=17.0, minSteerSpeed=18.5),
    {Bus.pt: 'chrysler_cusw'},
  )
  JEEP_GRAND_CHEROKEE = ChryslerPlatformConfig(  # includes 2017 Trailhawk
    [ChryslerCarDocs("Jeep Grand Cherokee 2016-18", video="https://www.youtube.com/watch?v=eLR9o2JkuRk")],
    ChryslerCarSpecs(wheelbase=2.71, steerRatio=16.7),
  )

  JEEP_GRAND_CHEROKEE_2019 = ChryslerPlatformConfig(  # includes 2020 Trailhawk
    [ChryslerCarDocs("Jeep Grand Cherokee 2019-21")],
    JEEP_GRAND_CHEROKEE.specs,
  )

  # Ram
  RAM_1500_5TH_GEN = ChryslerPlatformConfig(
    [ChryslerCarDocs("Ram 1500 2019-24", car_parts=CarParts.common([CarHarness.ram]))],
    ChryslerCarSpecs(wheelbase=3.88, steerRatio=16.3, minSteerSpeed=14.5),
    {Bus.pt: 'chrysler_ram_dt_generated'},
  )
  RAM_HD_5TH_GEN = ChryslerPlatformConfig(
    [
      ChryslerCarDocs("Ram 2500 2020-24", car_parts=CarParts.common([CarHarness.ram])),
      ChryslerCarDocs("Ram 3500 2019-24", car_parts=CarParts.common([CarHarness.ram])),
    ],
    ChryslerCarSpecs(wheelbase=3.785, steerRatio=15.61, minSteerSpeed=16.),
    {Bus.pt: 'chrysler_ram_hd_generated'},
  )


class CarControllerParams:
  # Safety ceilings. Must match opendbc/safety/modes/chrysler.h.
  # Friction-brake decel still uses the openpilot standard of -3.5 m/s^2. The only
  # stock friction-brake samples on the 2020 HD were about -0.3 m/s^2 and under a second.
  ACCEL_MIN = -3.5           # m/s^2. Stock friction brake reached -2.75; -3.5 is the usual cap.
  ACCEL_MAX = 2.0            # m/s^2 controller clip. The PI cap is get_pid_accel_limits.
  MAX_TORQUE = 740.0         # Nm Ram HD safety ceiling (raw 4960). 937 Nm stock kicks stay outside.
  MIN_TORQUE = -120.0        # Nm. Deepest stock request was -98 Nm.
  # Stock "no brake" is raw 4093, which decodes to 3.9943 m/s^2. 4.0 packs to raw 4094.
  INACTIVE_DECEL = 3.9943

  # Coast zone. For a request between 0 and COAST_BRAKE_ACCEL the friction brake stays off and the
  # engine torque falls toward COAST_TORQUE_FLOOR, so engine braking does the work. Measured closed
  # throttle decel with no brake (routes 0e/0f/10/11, T < -30 Nm, 4.6k windows) is -0.2 to -0.4 m/s^2
  # at every speed (median -0.33, p25 -0.41 at 27-49 mph), so a request shallower than this gets no
  # help from friction. -0.7 is about 0.3 m/s^2 past what the engine can deliver on the flat.
  COAST_BRAKE_ACCEL = -0.7  # m/s^2
  # Lowest engine torque request used outside brake mode. ENGINE_TORQ_MIN from the ECM is -80..-92 Nm
  # at 1250-1750 rpm (route 11) and stock requested down to -91 Nm without brake mode, so -60 is
  # always followed and leaves margin above the -80 sent in brake mode. The panda accepts -120.
  COAST_TORQUE_FLOOR = -60.0  # Nm
  # Ram HD drag-state torque window (vEgo >= DRAG_MIN_SPEED, outside brake mode). Route 16 follow: the
  # ECM torque follows the DAS_3 request 1:1 down to about -8 Nm, then falls to engine drag (about
  # -125 Nm, -0.43 m/s^2) over the next ~25 Nm, so a request of -0.2..-0.3 m/s^2 (raw map torque
  # -35..-8 Nm) flips the truck between -0.1 and -0.5 m/s^2 with 3-4.5 m/s^3 jerk.
  # raw = base + gain * accel. Drag state: entered at raw <= DRAG_ENTER_TORQUE (send COAST_TORQUE_FLOOR),
  # left at raw >= DRAG_EXIT_TORQUE after at least DRAG_MIN_DWELL s. Out of drag the request is never
  # below DRAG_WINDOW_FLOOR, so the -35..-8 Nm window is not requested. Reset on disengage, gas override,
  # brake pedal, brake mode and below DRAG_MIN_SPEED.
  # (Entry/exit rules by lead presence are described with the DRAG_ENTER_OVERSPEED constants below.)
  DRAG_MIN_SPEED = 15.0       # m/s
  DRAG_ENTER_TORQUE = -35.0   # Nm
  DRAG_EXIT_TORQUE = 20.0     # Nm
  DRAG_MIN_DWELL = 1.0        # s
  DRAG_WINDOW_FLOOR = -8.0    # Nm
  # No-lead cruise (CC.hudControl.leadVisible False and a set speed known): the drag state is driven by
  # overspeed = vEgo - set speed (CC.hudControl.setSpeed, the cluster set speed in m/s), not by the
  # PI-inflated request. Enter at DRAG_ENTER_OVERSPEED (3 mph, same size as the planner's no-lead buffer) when
  # the raw request is at or below DRAG_WINDOW_FLOOR, hold while above DRAG_RELEASE_OVERSPEED (0.75 mph) or
  # not decelerating, release at or below it once the (0.3 s filtered) aEgo is negative, or at/below the set
  # speed whatever aEgo does. Below 3 mph over with no lead the request is only floored at DRAG_WINDOW_FLOOR.
  DRAG_ENTER_OVERSPEED = 1.34     # m/s, 3 mph
  DRAG_RELEASE_OVERSPEED = 0.335  # m/s, 0.75 mph
  DRAG_AEGO_FILTER_TAU = 0.3      # s
  # With a lead (or no set speed): the raw -35 Nm entry above, but no re-entry for DRAG_LEAD_LOCKOUT s after a
  # window exit unless the commanded accel is at or below DRAG_LOCKOUT_ACCEL.
  DRAG_LEAD_LOCKOUT = 3.0         # s
  DRAG_LOCKOUT_ACCEL = -0.6       # m/s^2
  # Leaving drag through the window ramps the request up from DRAG_WINDOW_FLOOR at TORQUE_RISE_RATE instead
  # of jumping to the request.
  # Friction brake from this request down. Stopping (LongControlState.stopping) always brakes.
  BRAKE_ENTER_ACCEL = COAST_BRAKE_ACCEL
  # Once in brake mode, stay there until the request is back at or above this: COAST_BRAKE_ACCEL + 0.4.
  # -0.3 is about the closed-throttle decel, so the brake is released as soon as the engine alone is
  # enough. The 0.4 m/s^2 gap keeps a request hovering around the enter threshold from toggling
  # DECEL_REQ, and the old +0.05 exit would have held a light brake through the whole coast band.
  BRAKE_EXIT_ACCEL = -0.3  # m/s^2
  # Ram HD no-lead overspeed brake (no lead visible, a set speed known, entered at least DRAG_ENTER_OVERSPEED over it,
  # not stopping): the ACC_DECEL sent starts at the measured decel (aEgo filtered, never below COAST_BRAKE_ACCEL, never
  # above 0) and moves toward the request at NO_LEAD_BRAKE_JERK instead of stepping. A request at or below
  # NO_LEAD_BRAKE_BYPASS_ACCEL, a lead, stopping, the stop hold or the creep governor is never ramped.
  NO_LEAD_BRAKE_JERK = 0.4            # m/s^3
  NO_LEAD_BRAKE_BYPASS_ACCEL = -1.0   # m/s^2
  # Mild lead brake entry: ramp ACC_DECEL from the brake-entry threshold toward the request.
  # A plan or command at or below the bypass values, stopping, and FCW step immediately.
  LEAD_BRAKE_JERK = 1.5               # m/s^3
  LEAD_BRAKE_BYPASS_ACCEL = -1.2      # m/s^2
  LEAD_BRAKE_BYPASS_PLAN = -1.0       # m/s^2
  # While stopping, the friction brake asks for at least this much decel (unchanged: -0.25).
  STOPPING_BRAKE_ACCEL = -0.25  # m/s^2
  # Below this decel, also send the GR_MAX_REQ=4 stock used at the bottom of the hard stop.
  HARD_BRAKE_DECEL = -2.0
  # Full stop and hold (openpilot-long path only). No low-speed handback: the friction brake request
  # (DAS_3 ACC_DECEL_REQ + ACC_DECEL) stays on down to and at standstill. The stock standstill bits
  # (DAS_3 ACC_STANDSTILL bit 5, ACC_GO bit 6) are never sent: the panda rejects them and stock ACC
  # was never logged stopping, so the brake request alone does the holding.
  # Hold request once the truck is stopped. -1.2 m/s^2 is about 0.12 g: it holds a loaded 2500 on
  # about a 12% grade by itself, is well inside the panda's -3.5..0 range, and is firm enough to
  # beat idle creep. LongControl's own stopping ramp would go on to
  # CarParams.stopAccel (-2.0), which only adds pressure at 0 km/h, so the hold is pinned here.
  STOP_HOLD_DECEL = -1.2  # m/s^2
  # Enter the hold (while LongControl is stopping or the friction brake is on) once the truck is
  # actually stopped. ESP wheel speed reads exactly 0 at standstill, so 0.12 m/s is the last roll.
  STOP_HOLD_ENTER_SPEED = 0.12  # m/s
  # Below this speed (5 mph), once in friction brake mode, the -0.3 coast exit no longer applies and
  # the brake is released only by a drive-off request (STOP_HOLD_RELEASE_ACCEL), driver override or
  # disengage. Route 15 12:40:48: the exit fired at 1.1 mph, brake pressure went 410 -> 0 and the
  # truck crept away (idle torque is about +50 Nm, the engine cannot slow it).
  LOW_SPEED_BRAKE_SPEED = 2.24  # m/s
  # While rolling below that speed in brake mode, ACC_DECEL is the planner's request but at least this
  # much, so brake pressure never eases to 0 (the log showed ~410 counts at -0.3). Not the -1.2 hold.
  LOW_SPEED_BRAKE_DECEL = -0.3  # m/s^2
  # If the truck is rolling faster than this the hold is dropped and the normal brake logic
  # (enter -0.7, exit -0.3) takes over with the planner's request.
  STOP_HOLD_EXIT_SPEED = 1.0  # m/s
  # Release the hold when LongControl is no longer stopping and asks for at least this accel
  # (driving off needs no resume press). Torque then restarts from base(0) and rises 5 Nm per frame.
  STOP_HOLD_RELEASE_ACCEL = 0.1  # m/s^2
  # The hold decel ramps in no faster than this (from -0.3 to -1.2 in about 1.8 s) once stopped.
  STOP_HOLD_JERK = 0.5  # m/s^3
  # Ram HD creep governor (stop and go, behind a lead). A drive-off request from the hold that is not a real
  # launch keeps the friction brake request on and lets the ESP govern the creep, instead of dropping the
  # brake and letting idle creep (+0.5 m/s^2, route 23) run the truck to ~4.5 mph (route 22 16:46:37, 16:51:38).
  # ACC_DECEL steps from the hold to CREEP_GOV_START_DECEL, then ramps toward 0 at CREEP_GOV_RATE. While
  # creeping, ACC_DECEL = clip(CREEP_GOV_K * (v_cap - vEgo), STOP_HOLD_DECEL, 0), rate-limited at CREEP_GOV_RATE,
  # where v_cap = CREEP_GOV_SLOPE * (gap - reference gap), clipped to [CREEP_GOV_VMIN, CREEP_GOV_VMAX]. The
  # reference gap is the mean lead distance over the last CREEP_GOV_REF_TIME of the hold; the gap is low-passed
  # with CREEP_GOV_GAP_TAU. Route 23 (driver test): 330-480 brake pressure holds 1.5-3 mph against idle creep,
  # the truck breaks away near 300, and the -1.2 hold makes ~1400 (so a ~0 request is a light ride, not a release).
  CREEP_GOV_START_DECEL = -0.3   # m/s^2, first step out of the hold
  CREEP_GOV_RATE = 0.55          # m/s^3, ramp/ride rate limit (both directions)
  CREEP_GOV_K = 1.0              # (m/s^2) per (m/s) of speed error
  CREEP_GOV_SLOPE = 0.3          # (m/s) of cap per m of gap growth
  CREEP_GOV_VMIN = 0.224         # m/s (0.5 mph)
  CREEP_GOV_VMAX = 0.76          # m/s (1.7 mph): the sim overshoots by 0.2-0.4 mph, so this lands at ~2 mph
  CREEP_GOV_REF_TIME = 2.0       # s
  CREEP_GOV_GAP_TAU = 0.4        # s
  # The governor ends (normal release, as before) once the uncapped v_cap reaches LOW_SPEED_BRAKE_SPEED (the lead
  # is ~7.5 m further away than at the stop), on a lead lost for CREEP_GOV_LEAD_LOST_TIME, above LOW_SPEED_BRAKE_SPEED or when stopping.
  # Fallback if the ESP keeps holding at a ~0 request: CREEP_GOV_STILL_TIME at or above CREEP_GOV_NEAR_ZERO with
  # no motion (vEgo < CREEP_GOV_MOTION_SPEED) -> release the request; re-apply once rolling at or above
  # CREEP_GOV_REAPPLY_SPEED and within CREEP_GOV_REAPPLY_MARGIN of the cap. After a fallback, release again when
  # the governor wants 0 and the truck is CREEP_GOV_RELEASE_MARGIN under the cap.
  CREEP_GOV_LEAD_LOST_TIME = 0.5  # s; a shorter dropout keeps the last lead distance
  CREEP_GOV_NEAR_ZERO = -0.02    # m/s^2
  CREEP_GOV_STILL_TIME = 0.5     # s
  CREEP_GOV_MOTION_SPEED = 0.05  # m/s
  CREEP_GOV_REAPPLY_SPEED = 0.313  # m/s (0.7 mph)
  CREEP_GOV_REAPPLY_MARGIN = 0.05  # m/s
  CREEP_GOV_RELEASE_MARGIN = 0.15  # m/s
  # A planner request at or below BRAKE_ENTER_ACCEL, or deeper than the governor's request by more than this,
  # is applied at once (no ramp).
  CREEP_GOV_BRAKE_MARGIN = 0.3   # m/s^2
  # Real launch: the lead (CarControlSP.leadOne.aLeadK) accelerating at or above LEAD_LAUNCH_ACCEL for
  # LEAD_LAUNCH_TIME in a row. Then the brake is released at once, exactly as from the hold before. No lead at
  # the drive-off: released as before (nothing to creep behind).
  LEAD_LAUNCH_ACCEL = 0.25       # m/s^2
  LEAD_LAUNCH_TIME = 0.1         # s

  # Speed-dependent torque map: torque = interp(vEgo, TORQUE_MAP_BP, TORQUE_BASE) +
  # interp(vEgo, TORQUE_MAP_BP, TORQUE_GAIN) * accel. Fit from 4.5k one-second windows of routes
  # 0e, 0f, 10, 6 and 11 (ECM_1 torque tracks the DAS_3 request, so manual pedal torque counts).
  # BASE is the zero-accel hold torque, about 25 + 0.28 * v^2 Nm. GAIN is Nm per m/s^2 above that
  # hold and rises with speed as the gear gets taller. The old fixed 200 + 550 * accel was only
  # right near 25-28 m/s: it gave ~1.7 m/s^2 for a 0.3 request at 11 mph and ~0.2 at 65 mph.
  # GAIN at 25 m/s and above sits at the low edge of the thin data. 35 m/s is extrapolated.
  TORQUE_MAP_BP = [0., 5., 10., 15., 20., 25., 30., 35.]                    # m/s
  TORQUE_BASE = [10., 15., 30., 55., 95., 200., 255., 290.]                 # Nm at 0 m/s^2
  TORQUE_GAIN = [130., 200., 265., 360., 470., 540., 670., 670.]            # Nm / (m/s^2)
  # The PI accel cap is still the old line, (MAX_TORQUE_CMD - TORQUE_OFFSET) / TORQUE_FROM_ACCEL,
  # (720 - 200) / 550 ~= 0.945 m/s^2, at every speed above LAUNCH_ACCEL_BP[-1]. It is not used for the torque.
  # (Through the speed map that cap is 358 Nm at 13.4 m/s, 539 at 20, 710 at 25 and past 720 above ~25.3 m/s, where
  # the torque clip takes over.)
  TORQUE_FROM_ACCEL = 550.0  # Nm / (m/s^2), planner accel cap only
  TORQUE_OFFSET = 200.0      # Nm, planner accel cap only
  MIN_TORQUE_CMD = -120.0
  MAX_TORQUE_CMD = 720.0
  # Launch accel cap. The line above caps the PI output at ~0.945 m/s^2 at every speed, but the speed-based
  # torque map is far below 720 Nm at low speed (0.945 -> 133 Nm at 0 m/s, 280 Nm at 10 m/s, 358 Nm at 13.4 m/s)
  # and the truck delivers 1.0-1.4 m/s^2 for it, so every launch pinned at the cap while the plan asked 1.4-2.0
  # (Chronos drive, Dec 3 2026: 0-30 mph in 11 s). Up to LAUNCH_ACCEL_BP[1] the cap is LAUNCH_ACCEL_MAX[0], then
  # it fades linearly to the line cap at 13.4 m/s (30 mph). Above 30 mph nothing changes. Torque at the cap is
  # 192 Nm at 0 m/s, 316 Nm at 6 m/s and 358 Nm at 13.4 m/s (same as before), far under MAX_TORQUE_CMD.
  LAUNCH_ACCEL_BP = [0., 6., 13.4]          # m/s
  LAUNCH_ACCEL_MAX = [1.4, 1.4, 0.945]      # m/s^2 (last value = the line cap, never below it)
  # The DAS_3 engine torque request may rise at most this fast (decreases are not limited).
  # A 0.07 -> 0.9 m/s^2 planner ramp used to reach 720 Nm in under 2 s at ~1000 rpm, which
  # made the transmission kick down. 250 Nm/s is 5 Nm per 50 Hz DAS_3 frame.
  TORQUE_RISE_RATE = 250.0  # Nm/s
  # Gas override parks the request here. Stock median was about -90 Nm, MAX bit off.
  GAS_OVERRIDE_TORQUE = -90.0
  # Sent with ACC_DECEL. The hard stop held about -75 to -88 Nm.
  BRAKE_TORQUE = -80.0
  # DAS_5 wheel-torque raw 0. The packer turns a physical 0 Nm into 0x1E57, which
  # this truck never sends. -7767 Nm is raw 0, bytes 4-5 = 00 00.
  WHEEL_TORQUE_INACTIVE = -7767.0

  def __init__(self, CP):
    self.STEER_STEP = 2  # 50 Hz
    self.STEER_ERROR_MAX = 80
    if CP.carFingerprint in RAM_HD:
      self.STEER_DELTA_UP = 14
      self.STEER_DELTA_DOWN = 14
      self.STEER_MAX = 361  # higher than this faults the EPS
    elif CP.carFingerprint in RAM_DT:
      self.STEER_DELTA_UP = 6
      self.STEER_DELTA_DOWN = 6
      self.STEER_MAX = 350  # EPS allows more, up to 350?
    elif CP.carFingerprint in CUSW_CARS:
      self.STEER_STEP = 1  # 100 Hz
      self.STEER_DELTA_UP = 4
      self.STEER_DELTA_DOWN = 4
      self.STEER_MAX = 250  # TODO: Some CUSW will go to 261, some not quite, exact boundaries not yet determined
    else:
      self.STEER_DELTA_UP = 3
      self.STEER_DELTA_DOWN = 3
      self.STEER_MAX = 261  # higher than this faults the EPS


STEER_THRESHOLD = 120

RAM_DT = {CAR.RAM_1500_5TH_GEN, }
RAM_HD = {CAR.RAM_HD_5TH_GEN, }
RAM_CARS = RAM_DT | RAM_HD
CUSW_CARS = {CAR.JEEP_CHEROKEE_5TH_GEN, }


CHRYSLER_VERSION_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(0xf132)
CHRYSLER_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + \
  p16(0xf132)

CHRYSLER_SOFTWARE_VERSION_REQUEST = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.SYSTEM_SUPPLIER_ECU_SOFTWARE_NUMBER)
CHRYSLER_SOFTWARE_VERSION_RESPONSE = bytes([uds.SERVICE_TYPE.READ_DATA_BY_IDENTIFIER + 0x40]) + \
  p16(uds.DATA_IDENTIFIER_TYPE.SYSTEM_SUPPLIER_ECU_SOFTWARE_NUMBER)

CHRYSLER_RX_OFFSET = -0x280

FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br"[A-Z0-9_]{10} ?",
  requests=[
    Request(
      [CHRYSLER_VERSION_REQUEST],
      [CHRYSLER_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.abs, Ecu.eps, Ecu.srs, Ecu.fwdRadar, Ecu.combinationMeter],
      rx_offset=CHRYSLER_RX_OFFSET,
      bus=0,
    ),
    Request(
      [CHRYSLER_VERSION_REQUEST],
      [CHRYSLER_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.abs, Ecu.hybrid, Ecu.engine, Ecu.transmission],
      bus=0,
    ),
    Request(
      [CHRYSLER_SOFTWARE_VERSION_REQUEST],
      [CHRYSLER_SOFTWARE_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.engine, Ecu.transmission],
      bus=0,
    ),
  ],
  extra_ecus=[
    (Ecu.abs, 0x7e4, None),  # alt address for abs on hybrids, NOTE: not on all hybrid platforms
  ],
)

DBC = CAR.create_dbc_map()
