"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import inspect
from types import SimpleNamespace

import numpy as np

from opendbc.car import structs
from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from openpilot.sunnypilot.selfdrive.controls.lib.lane_change_accel import (LaneChangeAccel, LC_ACCEL_MAX, LC_JERK_MAX,
                                                                          LC_MIN_GAP_T, driver_cancelled,
                                                                          old_lead_too_close, target_side_blocked)

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection
Source = log.LongitudinalPlan.LongitudinalPlanSource


def lead(present=True, d=60., v=24., a=0.):
  return SimpleNamespace(present=present, dRel=d, vLead=v, aLeadK=a, aLeadTau=1.5, modelProb=0.99)


def car_state(left_bs=False, right_bs=False, left_blinker=True, right_blinker=False, pressed=False, torque=0.):
  return SimpleNamespace(leftBlindspot=left_bs, rightBlindspot=right_bs, leftBlinker=left_blinker,
                         rightBlinker=right_blinker, steeringPressed=pressed, steeringTorque=torque)


class FakeMpc:
  """Stands in for the lane-change LongitudinalMpc: its plan accel is plan_a, its source lead1."""
  def __init__(self, plan_a=1.5):
    self.plan_a = plan_a
    self.source = Source.lead1
    self.updates = []
    self.models = []
    self.x_sol = np.zeros((13, 3))
    self.a_prev = np.zeros(13)
    self.solver = SimpleNamespace(set=lambda *a: None)

  def set_weights(self, prev_accel_constraint=True, personality=None):
    pass

  def set_cur_state(self, v, a):
    pass

  def update(self, modelV2, radarstate, personality=None):  # same signature as LongitudinalMpc.update (checked below)
    self.models.append(modelV2)
    self.updates.append(radarstate)


def sm_lc(state=LCS.laneChangeStarting, direction=LCD.left, lead_one=None, lead_two=None, cs=None, lat_active=True,
          force_decel=False):
  meta = SimpleNamespace(laneChangeState=state, laneChangeDirection=direction)
  return {'modelV2': SimpleNamespace(meta=meta), 'carState': cs or car_state(),
          'radarState': SimpleNamespace(leadOne=lead_one or lead(), leadTwo=lead_two or lead(present=False)),
          'carControl': SimpleNamespace(latActive=lat_active), 'controlsState': SimpleNamespace(forceDecel=force_decel),
          'selfdriveState': SimpleNamespace(personality=log.LongitudinalPersonality.standard)}


def step(lca, sm, a_normal=-0.1, a_prev=-0.1, a_cruise=2.0, a_e2e=0.7, v_ego=25., reset_state=False,
         should_stop=False, fcw=False):
  return lca.update(sm, v_ego, reset_state, True, FakeMpc(), v_ego, a_prev, a_normal, Source.lead0, a_cruise, a_e2e,
                    should_stop, fcw, lambda mpc: mpc.plan_a)


class TestLaneChangeAccelLogic(OpenpilotTestCase):
  def setup_method(self):
    self.fresh()

  def test_fake_mpc_matches_real_signatures(self):
    # the fake above must stay call-compatible with the real MPC (a stale fake hid the Chronos merge crash)
    for name in ('update', 'set_weights', 'set_cur_state'):
      real = inspect.signature(getattr(LongitudinalMpc, name))
      fake = inspect.signature(getattr(FakeMpc, name))
      assert list(real.parameters) == list(fake.parameters), name

  def test_model_and_no_lead_stand_in_passed_to_mpc(self):
    sm = sm_lc()
    step(self.lca, sm)
    assert self.mpc.models[-1] is sm['modelV2']
    assert self.mpc.updates[-1].leadOne.modelProb == 0.0  # LongitudinalMpc.update reads leadOne.modelProb

  def fresh(self):
    self.mpc = FakeMpc()
    self.lca = LaneChangeAccel(self.mpc)

  def run_lc(self, sm, n=60, a_e2e=2.0):
    # e2e above the cap so this test can check the ramp and LC_ACCEL_MAX, not the model
    a, outs = -0.1, []
    for _ in range(n):
      a, src = step(self.lca, sm, a_prev=a, a_e2e=a_e2e)
      outs.append((a, src))
    return outs

  def test_lifts_during_lane_change_ramped_and_capped(self):
    outs = self.run_lc(sm_lc())
    accels = np.array([o[0] for o in outs])
    assert np.all(np.diff(accels) <= LC_JERK_MAX * DT_MDL + 1e-9)
    assert abs(accels[0] - (-0.1 + LC_JERK_MAX * DT_MDL)) < 1e-9
    assert abs(accels[-1] - LC_ACCEL_MAX) < 1e-9
    assert outs[-1][1] == Source.e2e or accels[-1] == LC_ACCEL_MAX
    # the lane-change MPC never sees the old lead, but keeps the target-lane (2 s) lead
    assert all(not r.leadOne.present for r in self.lca.mpc.updates)

  def test_target_lane_lead_passed_to_mpc(self):
    two = lead(d=40., v=24.)
    step(self.lca, sm_lc(lead_two=two))
    assert self.mpc.updates[-1].leadTwo is two

  def test_lift_limited_by_mpc_cruise_e2e(self):
    # target-lane plan (MPC without the old lead) slower than normal: no lift
    self.mpc.plan_a = -0.5
    assert step(self.lca, sm_lc()) == (-0.1, Source.lead0)
    # the cruise rule (never above the set speed) and the model's own accel cap the lift
    self.mpc.plan_a = 1.5
    a, src = step(self.lca, sm_lc(), a_prev=0.5, a_cruise=0.05)
    assert (a, src) == (0.05, Source.cruise)
    a, src = step(self.lca, sm_lc(), a_prev=0.5, a_e2e=0.2)
    assert (a, src) == (0.2, Source.e2e)

  def test_never_lowers_normal(self):
    a, src = step(self.lca, sm_lc(), a_normal=1.0, a_prev=1.0)
    assert (a, src) == (1.0, Source.lead0)

  def test_no_trigger_outside_starting(self):
    for state in (LCS.off, LCS.preLaneChange, LCS.laneChangeFinishing):
      assert step(self.lca, sm_lc(state=state)) == (-0.1, Source.lead0)
    assert step(self.lca, sm_lc(direction=LCD.none)) == (-0.1, Source.lead0)
    assert not self.mpc.updates

  def test_no_old_lead_no_change(self):
    assert step(self.lca, sm_lc(lead_one=lead(present=False))) == (-0.1, Source.lead0)
    assert not self.mpc.updates

  def assert_exit_latched(self, sm_abort, **kw):
    a = -0.1
    for _ in range(20):
      a, _ = step(self.lca, sm_lc(), a_prev=a)
    assert a > 0.3
    assert step(self.lca, sm_abort, a_prev=a, **kw) == (-0.1, Source.lead0)
    # stays off for the rest of this lane change even when the condition clears
    assert step(self.lca, sm_lc(), a_prev=-0.1) == (-0.1, Source.lead0)
    # a new lane change (state left laneChangeStarting) re-arms it
    step(self.lca, sm_lc(state=LCS.off))
    assert step(self.lca, sm_lc())[0] > -0.1

  def test_bsm_target_side_exits(self):
    self.assert_exit_latched(sm_lc(cs=car_state(left_bs=True)))

  def test_bsm_other_side_ignored(self):
    assert step(self.lca, sm_lc(cs=car_state(right_bs=True)))[0] > -0.1

  def test_bsm_right_lane_change(self):
    cs = car_state(left_blinker=False, right_blinker=True, right_bs=True)
    assert step(self.lca, sm_lc(direction=LCD.right, cs=cs)) == (-0.1, Source.lead0)

  def test_driver_cancel_exits(self):
    self.assert_exit_latched(sm_lc(cs=car_state(right_blinker=True)))
    self.fresh()
    self.assert_exit_latched(sm_lc(cs=car_state(pressed=True, torque=-100.)))

  def test_target_blinker_off_keeps_going(self):
    # the stalk is released ~2 s into the change while openpilot keeps steering
    assert step(self.lca, sm_lc(cs=car_state(left_blinker=False)))[0] > -0.1
    assert step(self.lca, sm_lc(cs=car_state(pressed=True, torque=80.)))[0] > -0.1

  def test_long_off_and_other_exits(self):
    self.assert_exit_latched(sm_lc(), reset_state=True)
    for kw, sm in (({'should_stop': True}, sm_lc()), ({'fcw': True}, sm_lc()), ({}, sm_lc(lat_active=False)),
                   ({}, sm_lc(force_decel=True))):
      self.fresh()
      self.assert_exit_latched(sm, **kw)

  def test_finish_returns_to_normal(self):
    a = -0.1
    for _ in range(20):
      a, _ = step(self.lca, sm_lc(), a_prev=a)
    assert step(self.lca, sm_lc(state=LCS.off), a_prev=a) == (-0.1, Source.lead0)
    assert step(self.lca, sm_lc(state=LCS.preLaneChange), a_prev=a) == (-0.1, Source.lead0)

  def test_old_lead_too_close_exits(self):
    self.assert_exit_latched(sm_lc(lead_one=lead(d=20., v=25.)))


class TestOldLeadSafetyNet(OpenpilotTestCase):
  def test_criterion(self):
    v = 25.
    req = LC_MIN_GAP_T * v
    # same speed: the truck's own LC_ACCEL_MAX (0.9 m/s^2) over 3 s closes 4.05 m
    assert not old_lead_too_close(lead(d=req + 4.15, v=v), v)
    assert old_lead_too_close(lead(d=req + 3.95, v=v), v)
    # closing at 3 m/s: 9 m more
    assert not old_lead_too_close(lead(d=req + 13.15, v=v - 3.), v)
    assert old_lead_too_close(lead(d=req + 12.95, v=v - 3.), v)
    # a braking lead counts, an accelerating one does not
    assert old_lead_too_close(lead(d=req + 6., v=v, a=-1.), v)
    assert old_lead_too_close(lead(d=req + 2.6, v=v, a=2.), v)
    # a faster lead pulling away
    assert not old_lead_too_close(lead(d=req, v=v + 3.), v)
    assert not old_lead_too_close(lead(present=False), v)
    # 10 m floor at low speed
    assert old_lead_too_close(lead(d=12., v=8.), 8.)

  def test_bsm_and_cancel_helpers(self):
    assert target_side_blocked(car_state(left_bs=True), LCD.left)
    assert not target_side_blocked(car_state(left_bs=True), LCD.right)
    assert target_side_blocked(car_state(right_bs=True), LCD.right)
    assert not driver_cancelled(car_state(), LCD.left)
    assert not driver_cancelled(car_state(left_blinker=False), LCD.left)
    assert driver_cancelled(car_state(right_blinker=True), LCD.left)
    assert driver_cancelled(car_state(pressed=True, torque=-50.), LCD.left)
    assert not driver_cancelled(car_state(pressed=True, torque=50.), LCD.left)
    assert driver_cancelled(car_state(left_blinker=True, right_blinker=False), LCD.right)
    assert driver_cancelled(car_state(left_blinker=False, pressed=True, torque=50.), LCD.right)
    assert driver_cancelled(car_state(), LCD.none)


# Full planner (real MPC): an old-lane lead 45 m ahead at 22 m/s, truck at 25 m/s, set speed 31 m/s.
def make_cp(brand="chrysler", fingerprint="RAM_HD_5TH_GEN", long=True):
  CP = structs.CarParams()
  CP.brand = brand
  CP.carFingerprint = fingerprint
  CP.openpilotLongitudinalControl = long
  CP.pcmCruise = not long
  CP.longitudinalActuatorDelay = 0.5
  return CP


class PlannerSm(dict):
  def __init__(self, v_ego=25., v_cruise_kph=111.6, lead_one=(45., 22.), lead_two=None, lcs=LCS.off, lcd=LCD.none,
               left_bs=False, e2e=0.7):
    super().__init__()
    for s in ('carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'carControl', 'liveMapDataSP',
              'carStateSP', 'gpsLocation', 'gpsLocationExternal', 'vehicleParameters'):
      self[s] = messaging.new_message(s).__getattr__(s)
    self.v_ego = v_ego
    cs = self['carState']
    cs.vEgo, cs.vCruise, cs.vCruiseCluster = v_ego, v_cruise_kph, v_cruise_kph
    cs.leftBlinker, cs.leftBlindspot = lcd == LCD.left, left_bs
    self['controlsState'].longControlState = LongCtrlState.pid
    self['selfdriveState'].enabled = True
    self['selfdriveState'].personality = log.LongitudinalPersonality.standard
    self['carControl'].enabled = True
    self['carControl'].latActive = True
    self['carControl'].longActive = True
    self['modelV2'].meta.laneChangeState = lcs
    self['modelV2'].meta.laneChangeDirection = lcd
    self['modelV2'].action.desiredAcceleration = e2e
    md = self['modelV2']
    # the planner now feeds the model's lead trajectories to the MPC (upstream #39445): three leads like modeld
    for model_lead in md.init('leadsV3', len(ModelConstants.LEAD_T_OFFSETS)):
      model_lead.t = ModelConstants.LEAD_T_IDXS
      model_lead.x = [0.] * len(ModelConstants.LEAD_T_IDXS)
      model_lead.v = [0.] * len(ModelConstants.LEAD_T_IDXS)
      model_lead.a = [0.] * len(ModelConstants.LEAD_T_IDXS)
    md.velocity.x = [v_ego] * ModelConstants.IDX_N
    md.orientationRate.z = [1e-4] * ModelConstants.IDX_N  # straight road (exactly 0 divides by zero in SCC-V)
    md.position.x = [float(v_ego * t) for t in ModelConstants.T_IDXS]
    md.position.t = ModelConstants.T_IDXS  # AccelBoost reads the plan's average speed from position
    self.lead_one, self.lead_two = lead_one, lead_two

  def advance(self, a, t):
    # open loop: the leads keep their speed, the truck keeps v_ego; only the gap changes with time
    rs = self['radarState']
    for name, ld in (('leadOne', self.lead_one), ('leadTwo', self.lead_two)):
      out = getattr(rs, name)
      out.present = ld is not None
      if ld is not None:
        out.dRel, out.vLead, out.vLeadK, out.aLeadK, out.aLeadTau, out.modelProb = ld[0], ld[1], ld[1], 0., 1.5, 0.99
        out.vRel = ld[1] - self.v_ego
    # the model's own leads follow the radar ones (0 = old lane, 1 = the one expected in 2 s); lead speed constant
    for j, ld in enumerate((self.lead_one, self.lead_two)):
      model_lead = self['modelV2'].leadsV3[j]
      model_lead.prob = 0.99 if ld is not None else 0.
      if ld is not None:
        model_lead.x = [ld[0] + (ld[1] - self.v_ego) * t for t in ModelConstants.LEAD_T_IDXS]
        model_lead.v = [ld[1]] * len(ModelConstants.LEAD_T_IDXS)


def run_planner(CP, sm, n=60):
  planner = LongitudinalPlanner(CP, structs.CarParamsSP(), init_v=sm.v_ego)
  out = []
  for i in range(n):
    sm.advance(0., i * DT_MDL)
    planner.update(sm)
    out.append((planner.output_a_target, planner.mpc.source))
  return np.array([o[0] for o in out]), [o[1] for o in out]


class TestLaneChangeAccelPlanner(OpenpilotTestCase):
  def test_ram_hd_lifts_in_lane_change(self):
    base, _ = run_planner(make_cp(), PlannerSm())
    # e2e above the cap so the lift is limited by LC_ACCEL_MAX, not the model
    lc, src = run_planner(make_cp(), PlannerSm(lcs=LCS.laneChangeStarting, lcd=LCD.left, e2e=2.0))
    assert np.max(base) < 0.15
    assert np.max(lc) <= LC_ACCEL_MAX + 1e-6
    assert lc[-1] > LC_ACCEL_MAX - 0.05
    assert np.all(np.diff(lc) <= LC_JERK_MAX * DT_MDL + 1e-6)
    assert np.all(lc >= base - 1e-6)

  def test_lane_change_with_lead_solves_second_mpc(self):
    # the exact path that crashed plannerd on the Chronos first drive: engaged + lane change + old-lane lead, real MPCs
    for lead_two in (None, (60., 26.)):
      sm = PlannerSm(lcs=LCS.laneChangeStarting, lcd=LCD.left, lead_two=lead_two)
      planner = LongitudinalPlanner(make_cp(), structs.CarParamsSP(), init_v=sm.v_ego)
      assert planner.lane_change_accel is not None
      active = []
      for i in range(30):
        sm.advance(0., i * DT_MDL)
        planner.update(sm)  # must not raise
        active.append(planner.lane_change_accel.active)
        assert np.isfinite(planner.output_a_target)
        assert planner.lane_change_accel.mpc.solution_status == 0 or not planner.lane_change_accel.active
      assert any(active)  # the second (lane-change) MPC really ran

  def test_target_lane_lead_respected(self):
    # the model's 2 s lead (target lane) closer and slower than the old lead: it is the cap, nothing to lift
    lc, _ = run_planner(make_cp(), PlannerSm(lcs=LCS.laneChangeStarting, lcd=LCD.left, lead_two=(25., 22.)))
    base, _ = run_planner(make_cp(), PlannerSm(lead_two=(25., 22.)))
    assert np.max(base) < 0.
    assert np.allclose(lc, base, atol=1e-6)
    # a target-lane lead at our speed a bit inside the follow distance: lifted from the old lead's braking, but the
    # truck does not accelerate toward it
    lc, _ = run_planner(make_cp(), PlannerSm(lcs=LCS.laneChangeStarting, lcd=LCD.left, lead_two=(30., 25.)))
    base, _ = run_planner(make_cp(), PlannerSm(lead_two=(30., 25.)))
    assert np.all(lc >= base - 1e-6)
    assert np.max(lc) < 0.

  def test_bsm_no_lift(self):
    lc, _ = run_planner(make_cp(), PlannerSm(lcs=LCS.laneChangeStarting, lcd=LCD.left, left_bs=True))
    base, _ = run_planner(make_cp(), PlannerSm())
    assert np.allclose(lc, base, atol=1e-6)

  def test_close_old_lead_followed(self):
    lc, _ = run_planner(make_cp(), PlannerSm(lcs=LCS.laneChangeStarting, lcd=LCD.left, lead_one=(22., 24.)))
    base, _ = run_planner(make_cp(), PlannerSm(lead_one=(22., 24.)))
    assert np.allclose(lc, base, atol=1e-6)

  def test_other_cars_and_long_off_unchanged(self):
    for CP in (make_cp("honda", "HONDA_CIVIC"), make_cp("chrysler", "RAM_1500_5TH_GEN"),
               make_cp("chrysler", "RAM_HD_5TH_GEN", long=False)):
      planner = LongitudinalPlanner(CP, structs.CarParamsSP())
      assert planner.lane_change_accel is None
      lc, _ = run_planner(CP, PlannerSm(lcs=LCS.laneChangeStarting, lcd=LCD.left))
      base, _ = run_planner(CP, PlannerSm())
      assert np.allclose(lc, base, atol=1e-6)
