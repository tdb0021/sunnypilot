"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import inspect
import sys
import types
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from openpilot.common.parameterized import parameterized
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase

from openpilot.sunnypilot.selfdrive.controls.lib import follow_gap_confirm as fgc
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import AccelBoostSP, ACCEL_BOOST_MAX
from openpilot.sunnypilot.selfdrive.controls.lib.follow_gap_confirm import FollowGapConfirm, FollowGapDetector

AGGRESSIVE, STANDARD, RELAXED = (log.LongitudinalPersonality.aggressive, log.LongitudinalPersonality.standard,
                                 log.LongitudinalPersonality.relaxed)
V = 29.06  # 65 mph
D = 55.0  # m, ~180 ft
BIAS = 1.1  # m/s: a truly same-speed lead reads this slow (2.5 mph)


def import_long_mpc():
  """long_mpc needs the aarch64 acados solver .so (committed on the device, absent on a dev box). Everything these tests use
  is plain numpy, so when only that .so is missing, stub the solver class."""
  try:
    from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
  except ImportError:
    name = 'openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.c_generated_code.acados_ocp_solver_pyx'
    stub = types.ModuleType(name)
    stub.AcadosOcpSolverCython = type('AcadosOcpSolverCython', (), {})
    sys.modules[name] = stub
    from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
  return long_mpc


class Lead:
  """A lead stream at 20 Hz: dRel, the lead's true speed, and what the vision model reports (true - BIAS)."""

  def __init__(self, d=D, v_ego=V, v_lead=V, bias=BIAS, noise=0.0, seed=1):
    self.t, self.d, self.v_ego, self.v_lead, self.bias, self.noise = 100.0, d, v_ego, v_lead, bias, noise
    self.rng = np.random.default_rng(seed)

  def step(self, det, v_ego=None, v_lead=None, report=None, d_step=0.0):
    """Advance one cycle (gap integrates the speed difference), feed the detector, return confirmed."""
    if v_ego is not None:
      self.v_ego = v_ego
    if v_lead is not None:
      self.v_lead = v_lead
    self.t += DT_MDL
    self.d += (self.v_lead - self.v_ego) * DT_MDL + d_step
    rep = self.v_lead - self.bias if report is None else report
    return det.step(self.t, self.d + self.noise * self.rng.standard_normal(), self.v_ego, rep, True)

  def run(self, det, secs, **kw):
    out = False
    for _ in range(int(round(secs / DT_MDL))):
      out = self.step(det, **kw)
    return out


def confirmed_detector(**kw):
  det = FollowGapDetector()
  lead = Lead(**kw)
  lead.run(det, 3.2)
  assert det.confirmed
  lead.run(det, 2.5)  # ramp in
  assert det.w == 1.0
  return det, lead


def make_sm(personality=AGGRESSIVE, enabled=True, long_active=True, present=True, d=D, v_ego=V, v_lead=V - BIAS, t=100.0):
  lead = SimpleNamespace(present=present, dRel=d, vLead=v_lead)
  data = {'radarState': SimpleNamespace(leadOne=lead), 'carState': SimpleNamespace(vEgo=v_ego),
          'selfdriveState': SimpleNamespace(enabled=enabled, personality=personality),
          'carControl': SimpleNamespace(longActive=long_active)}
  return data, {'radarState': int(t * 1e9)}


class SM(dict):
  def __init__(self, t=100.0, **kw):
    data, self.logMonoTime = make_sm(t=t, **kw)
    super().__init__(data)


def drive(fg, secs, t0=100.0, **kw):
  """Run FollowGapConfirm for secs of a perfectly steady lead; return the last answer and the next t."""
  out, t = None, t0
  for _ in range(int(round(secs / DT_MDL))):
    t += DT_MDL
    out = fg.update(SM(t=t, **kw))
  return out, t


class TestGates(OpenpilotTestCase):
  def test_ram_hd_aggressive_engaged_confirms_and_blends(self):
    fg = FollowGapConfirm(True)
    out, _ = drive(fg, 6.0)
    assert fg.det.confirmed and fg.w == 1.0
    assert out is not None and abs(out - V) < 1e-9  # w = 1: the lead is planned at our speed

  def test_blend_formula(self):
    fg = FollowGapConfirm(True)
    out, t = drive(fg, 3.5)  # ramping in
    assert 0.0 < fg.w < 1.0
    v_lead = V - BIAS
    assert abs(out - (v_lead + fg.w * (V - v_lead))) < 1e-9

  def test_other_cars_never_change(self):
    fg = FollowGapConfirm(False)
    out, _ = drive(fg, 10.0)
    assert out is None and fg.w == 0.0 and not fg.det.confirmed and fg.det.last is None

  @parameterized.expand([(STANDARD,), (RELAXED,)])
  def test_other_personalities_never_change(self, personality):
    fg = FollowGapConfirm(True)
    out, _ = drive(fg, 10.0, personality=personality)
    assert out is None and fg.w == 0.0 and not fg.det.confirmed

  @parameterized.expand([({'enabled': False},), ({'long_active': False},), ({'enabled': False, 'long_active': False},)])
  def test_disengaged_never_changes_and_resets(self, kw):
    fg = FollowGapConfirm(True)
    out, t = drive(fg, 6.0)
    assert out is not None
    out, t = drive(fg, 0.5, t0=t, **kw)
    assert out is None and fg.w == 0.0 and not fg.det.confirmed
    out, t = drive(fg, 2.0, t0=t)  # re-engaged: needs a fresh 3 s
    assert out is None
    out, _ = drive(fg, 3.5, t0=t)
    assert out is not None

  def test_no_lead(self):
    fg = FollowGapConfirm(True)
    out, _ = drive(fg, 6.0, present=False)
    assert out is None and fg.w == 0.0

  def test_lead_at_or_above_our_speed_untouched(self):
    fg = FollowGapConfirm(True)
    out, _ = drive(fg, 6.0, v_lead=V + 0.2)
    assert fg.det.confirmed and out is None  # only a lead that reads slower than us is raised to our speed

  def test_duplicate_radar_frame_keeps_answer(self):
    fg = FollowGapConfirm(True)
    out, t = drive(fg, 6.0)
    again = fg.update(SM(t=t))
    assert again == out

  def test_planner_hook_sets_boost_lead_and_is_gated(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
    for platform, expect in ((True, True), (False, False)):
      p = LongitudinalPlannerSP.__new__(LongitudinalPlannerSP)
      p.follow_gap = FollowGapConfirm(platform)
      p.accel_boost_sp = AccelBoostSP()
      t, got = 100.0, None
      for _ in range(120):
        t += DT_MDL
        got = LongitudinalPlannerSP.update_follow_gap(p, SM(t=t))
      assert (got is not None) == expect
      assert p.accel_boost_sp.lead_v_eff == got

  def test_planner_passes_override_to_mpc(self):
    """wiring: the planner computes the override before mpc.update and hands it to the MPC (the solver cannot run on a dev box)"""
    src = inspect.getsource(import_planner().LongitudinalPlanner.update)
    assert src.index('update_follow_gap(self, sm)') < src.index('self.mpc.update(')
    assert 'lead_v_eff=lead_v_eff' in src


def import_planner():
  import_long_mpc()
  from openpilot.selfdrive.controls.lib import longitudinal_planner
  return longitudinal_planner


class TestConfirm(OpenpilotTestCase):
  def test_confirms_after_three_seconds_not_before(self):
    det, lead = FollowGapDetector(), Lead()
    assert not lead.run(det, 2.0) and det.w == 0.0
    assert not lead.run(det, 0.3)  # 2.3 s: window not yet 80% full
    assert lead.run(det, 0.7)  # 3.0 s
    assert det.confirmed

  def test_weight_ramps_in_over_two_seconds(self):
    det, lead = FollowGapDetector(), Lead()
    while not lead.step(det):
      assert lead.t < 110.0
    assert 0.0 < det.w <= DT_MDL / fgc.RAMP_UP + 1e-9  # first confirmed cycle
    lead.run(det, 1.0)
    assert 0.45 < det.w < 0.6
    lead.run(det, 1.1)
    assert det.w == 1.0

  def test_noisy_steady_lead_confirms_most_of_the_time(self):
    det, lead = FollowGapDetector(), Lead(noise=0.33, seed=3)
    n = on = 0
    for i in range(int(90 / DT_MDL)):
      c = lead.step(det)
      if i * DT_MDL > 6.0:
        n += 1
        on += c
    assert on / n > 0.9, on / n

  @parameterized.expand([(0.6,), (1.5,), (3.0,)])
  def test_closing_lead_never_confirms(self, closing):
    det, lead = FollowGapDetector(), Lead(d=100.0, noise=0.33)
    n = on = 0
    for _ in range(int(20 / DT_MDL)):
      on += lead.step(det, v_lead=V - closing)
      n += 1
    assert on == 0

  def test_ordinary_slow_reading_does_not_block(self):
    for bias in (0.6, 1.1, 1.5):  # 1.3-3.4 mph under: truly same speed
      det, lead = FollowGapDetector(), Lead(bias=bias, noise=0.33, seed=7)
      assert lead.run(det, 4.0), bias

  def test_reading_far_too_slow_blocks_confirm(self):
    det, lead = FollowGapDetector(), Lead(bias=1.8)  # reads 4 mph slower than ego, gap steady
    assert not lead.run(det, 6.0)

  def test_out_of_range_or_slow_ego_never_confirms(self):
    for kw in ({'d': 15.0}, {'d': 130.0}, {'v_ego': 7.0, 'v_lead': 7.0}):
      det, lead = FollowGapDetector(), Lead(**kw)
      assert not lead.run(det, 6.0), kw

  def test_fit_residual_limit(self):
    det, lead = FollowGapDetector(), Lead(noise=2.5, seed=5)  # far noisier than the 0.3-0.8 m of real vision dRel
    assert not lead.run(det, 8.0)


class TestRelease(OpenpilotTestCase):
  def assert_released(self, det, reason, instant):
    assert not det.confirmed
    assert det.releases.get(reason) == 1, det.releases
    if instant:
      assert det.w == 0.0

  def test_reading_drops_3mph_instant(self):
    det, lead = confirmed_detector(bias=0.3)
    for _ in range(100):
      lead.step(det, report=V - 0.3 - 1.4)  # the reported lead drops 1.4 m/s (3.1 mph) from where it was at confirm; 1.7 m/s under ego
      if not det.confirmed:
        break
    self.assert_released(det, 'reads_slow', True)

  def test_reading_under_ego_by_4mph_instant(self):
    det, lead = confirmed_detector(bias=0.9)
    for i in range(400):
      lead.step(det, report=V - 0.9 - 1.2 * min(i * DT_MDL / 3.0, 1.0))  # drifts 1.2 m/s (< the 1.34 drop rule) to 2.1 m/s under ego
      if not det.confirmed:
        break
    self.assert_released(det, 'reads_slow', True)

  def test_closing_hard_when_ego_accelerates_into_the_gap(self):
    det, lead = confirmed_detector()
    v = V
    for _ in range(200):
      v += 1.5 * DT_MDL
      lead.step(det, v_ego=v, report=v - 0.5)  # consistent reading, lead speed unchanged: the truck closes at >1.2 m/s
      if not det.confirmed:
        break
    self.assert_released(det, 'closing_hard', True)

  def test_lead_slowing_soft_ramps_out_over_four_seconds(self):
    det, lead = confirmed_detector()
    v = V
    for _ in range(300):
      v = max(v - 0.5 * DT_MDL, V - 1.1)  # lead slows 1.1 m/s over 2.2 s; the reading never moves
      lead.step(det, v_lead=v, report=V - BIAS)
      if not det.confirmed:
        break
    assert not det.confirmed and det.releases.get('lead_slowing') == 1, det.releases
    assert 0.9 < det.w < 1.0  # not an instant drop
    ws = []
    for _ in range(int(4.5 / DT_MDL)):
      lead.step(det, v_lead=v, report=V - BIAS)
      ws.append(det.w)
      assert not det.confirmed
    assert all(a >= b for a, b in zip(ws, ws[1:], strict=False))
    assert 0.2 < ws[int(2.0 / DT_MDL)] < 0.7  # about half way after 2 s
    assert ws[-1] == 0.0
    assert ws[int(3.8 / DT_MDL)] > 0.0

  def test_lead_slowing_fast_is_instant(self):
    """the soft rule (0.8 m/s) fires first on a fast slowdown; the instant rule (1.6 m/s) still applies while it ramps out"""
    det, lead = confirmed_detector()
    v = V
    for _ in range(100):
      v -= 2.5 * DT_MDL
      lead.step(det, v_lead=v, report=V - BIAS)  # reading frozen so only the gap sees it
      if not det.confirmed:
        break
    assert not det.confirmed and det.releases.get('lead_slowing') == 1, det.releases
    for _ in range(40):
      v -= 2.5 * DT_MDL
      lead.step(det, v_lead=v, report=V - BIAS)
      if det.w == 0.0:
        break
    assert det.w == 0.0 and any(k.startswith('ramp_out_') for k in det.releases), det.releases

  def test_instant_rules_still_apply_while_ramping_out(self):
    det, lead = confirmed_detector()
    v = V
    for _ in range(300):
      v = max(v - 0.5 * DT_MDL, V - 1.1)
      lead.step(det, v_lead=v, report=V - BIAS)
      if not det.confirmed:
        break
    assert 0.9 < det.w < 1.0 and det.releases.get('lead_slowing') == 1
    for _ in range(100):  # now the reported lead drops 1.6 m/s as well
      lead.step(det, v_lead=v, report=V - BIAS - 1.6)
      if det.w == 0.0:
        break
    assert det.w == 0.0 and det.releases.get('ramp_out_reads_slow') == 1, det.releases

  def test_leaving_range_instant(self):
    det, lead = confirmed_detector(d=117.0)
    for _ in range(600):
      lead.step(det, v_lead=V + 0.3, report=V + 0.3 - BIAS * 0)  # slowly opening past 120 m (reading at our speed)
      if not det.confirmed:
        break
    self.assert_released(det, 'range', True)

  def test_ego_below_8ms_instant(self):
    det, lead = confirmed_detector(d=60.0, v_ego=9.0, v_lead=9.0, bias=0.3)
    lead.step(det, v_ego=7.5, v_lead=7.5, report=7.2)
    self.assert_released(det, 'range', True)

  def test_dwell_two_seconds_after_release(self):
    det, lead = confirmed_detector()
    for _ in range(60):
      lead.step(det, report=V - BIAS - 2.0)
      if not det.confirmed:
        break
    assert not det.confirmed
    t_rel = det.t_rel
    n = 0
    while not lead.step(det) and n < 400:  # reading back to normal, gap still steady
      n += 1
    assert det.confirmed and lead.t - t_rel >= fgc.DWELL - 1e-9


class TestReset(OpenpilotTestCase):
  def test_dRel_jump_resets_and_needs_a_fresh_window(self):
    det, lead = confirmed_detector(d=90.0)
    lead.step(det, d_step=-32.0)  # a closer car takes over (cut-in / lead change)
    assert not det.confirmed and det.w == 0.0 and det.releases.get('jump') == 1
    assert not lead.run(det, 2.0)
    assert lead.run(det, 1.2)

  def test_small_jitter_is_not_a_lead_change(self):
    det, lead = confirmed_detector()
    lead.step(det, d_step=3.0)  # a 3 m vision flicker
    assert det.confirmed and det.releases.get('jump') is None

  def test_lead_lost_resets(self):
    det, lead = confirmed_detector()
    assert not det.step(lead.t + DT_MDL, None, V, V, True)
    assert det.w == 0.0 and det.last is None
    lead.d = D
    assert not lead.run(det, 2.0)
    assert lead.run(det, 1.2)

  def test_inactive_resets(self):
    det, lead = confirmed_detector()
    assert not det.step(lead.t + DT_MDL, D, V, V - BIAS, False)
    assert det.w == 0.0 and not det.confirmed

  def test_gap_in_samples_resets(self):
    det, lead = confirmed_detector()
    lead.t += 0.7  # no radar for 0.7 s
    lead.step(det)
    assert not det.confirmed and det.releases.get('jump') == 1


class TestBoostGate(OpenpilotTestCase):
  def settle(self, v_lead, lead_v_eff=None, d=D, personality=0, present=True):
    sm = {'modelV2': SimpleNamespace(meta=SimpleNamespace(disengagePredictions=SimpleNamespace(
            brakePressProbs=[0, 0.01, 0, 0, 0, 0], gasPressProbs=[0, 0.96, 0, 0, 0, 0])),
          action=SimpleNamespace(shouldStop=False, desiredCurvature=0.0)),
          'carState': SimpleNamespace(vEgo=V), 'selfdriveState': SimpleNamespace(enabled=True, personality=personality),
          'radarState': SimpleNamespace(leadOne=SimpleNamespace(present=present, vLead=v_lead, dRel=d))}
    b = AccelBoostSP(far_lead_deadband=True)
    b.lead_v_eff = lead_v_eff
    for _ in range(200):
      b.update(sm, 0.0, 9.0, 9.0)
    return b.total_boost

  def test_reading_slow_lead_shuts_boost_without_override(self):
    assert self.settle(V - BIAS - 0.5) == 0.0  # 3 mph under at 55 m: the gate is shut today

  def test_override_opens_gate_to_half(self):
    assert abs(self.settle(V - BIAS - 0.5, lead_v_eff=V) - 0.5 * ACCEL_BOOST_MAX[0]) < 1e-6

  def test_no_override_is_bit_identical(self):
    for v_lead in (V - 4.0, V - 1.0, V, V + 1.0):
      assert self.settle(v_lead, lead_v_eff=None) == self.settle(v_lead)

  def test_partial_blend_is_between(self):
    full = self.settle(V - 2.0, lead_v_eff=V)
    half = self.settle(V - 2.0, lead_v_eff=V - 1.0)
    none = self.settle(V - 2.0)
    assert none <= half <= full

  def test_override_ignored_without_lead(self):
    assert self.settle(0.0, lead_v_eff=V, present=False) == self.settle(0.0, present=False)

  def test_deadband_still_applies_on_top(self):
    # 110 m: the 617b96d4 far-lead deadband already half-opens the gate for a lead reading 4 mph slow
    assert self.settle(V - 1.8, d=110.0) == self.settle(V - 1.8, lead_v_eff=V, d=110.0) == 0.5 * ACCEL_BOOST_MAX[0]


def lead_ns(d=60.0, v=28.0, a=0.0, present=True, prob=1.0):
  return SimpleNamespace(present=present, dRel=d, vLead=v, aLeadK=a, aLeadTau=0.3, modelProb=prob)


def make_mpc(v_ego=30.0, fade=False):
  long_mpc = import_long_mpc()
  m = long_mpc.LongitudinalMpc.__new__(long_mpc.LongitudinalMpc)
  m.fade_stop_distance = fade
  m.x0 = np.array([0.0, v_ego, 0.0])
  m.x_sol = np.zeros((long_mpc.N + 1, 3))
  m.x_sol[:, 1] = v_ego
  m.yref = np.zeros((long_mpc.N + 1, long_mpc.COST_DIM))
  m.params = np.zeros((long_mpc.N + 1, long_mpc.PARAM_DIM))
  m.a_prev = np.zeros(long_mpc.N + 1)
  m.crash_cnt = 0.0
  m.solver = SimpleNamespace(set=lambda *a, **k: None, cost_set=lambda *a, **k: None)
  m.run = lambda: None  # the acados solve is not what is under test
  return long_mpc, m


class TestMpcInput(OpenpilotTestCase):
  def update(self, m, lead_one, lead_two=None, **kw):
    radar = SimpleNamespace(leadOne=lead_one, leadTwo=lead_two or lead_ns(present=False))
    m.update(radar, personality=AGGRESSIVE, **kw)
    return m

  def test_no_override_is_bit_identical(self):
    long_mpc, a = make_mpc()
    _, b = make_mpc()
    self.update(a, lead_ns())
    self.update(b, lead_ns(), lead_v_eff=None)
    assert np.array_equal(a.params, b.params) and a.source == b.source
    # and the obstacle is the plain reported lead
    xl = long_mpc.LongitudinalMpc.extrapolate_lead(60.0, 28.0, 0.0, 0.3)
    assert np.allclose(a.params[:, 2], xl[:, 0] + xl[:, 1] ** 2 / 5.0)

  def test_override_plans_the_follow_distance_for_the_effective_speed(self):
    long_mpc, m = make_mpc()
    self.update(m, lead_ns(d=60.0, v=28.0), lead_v_eff=30.0)
    xl = long_mpc.LongitudinalMpc.extrapolate_lead(60.0, 30.0, 0.0, 0.3)
    assert np.allclose(m.params[:, 2], xl[:, 0] + xl[:, 1] ** 2 / 5.0)
    _, ref = make_mpc()
    self.update(ref, lead_ns(d=60.0, v=28.0))
    assert np.all(m.params[:, 2] > ref.params[:, 2])  # more room for the same lead: the desired gap is shorter

  def test_override_uses_effective_speed_in_stop_distance_fade(self):
    long_mpc, m = make_mpc(fade=True)
    seen = {}
    real = long_mpc.get_stop_distance_params
    long_mpc.get_stop_distance_params = lambda v_ego, v_lead, t_follow, *a, **k: seen.update(v_lead=np.array(v_lead)) or real(v_ego, v_lead, t_follow, *a, **k)
    try:
      self.update(m, lead_ns(d=60.0, v=4.0), lead_v_eff=30.0)  # contrived: only to see which lead speed the fade is given
    finally:
      long_mpc.get_stop_distance_params = real
    assert np.allclose(seen['v_lead'][0], 30.0)

  def test_leadtwo_untouched(self):
    long_mpc, m = make_mpc()
    two = lead_ns(d=35.0, v=25.0)  # leadTwo is the nearer obstacle
    self.update(m, lead_ns(d=60.0, v=28.0), two, lead_v_eff=30.0)
    xl2 = long_mpc.LongitudinalMpc.extrapolate_lead(35.0, 25.0, 0.0, 0.3)
    assert np.allclose(m.params[:, 2], xl2[:, 0] + xl2[:, 1] ** 2 / 5.0)
    assert m.source == long_mpc.MPC_SOURCES[1]

  def test_fcw_uses_the_original_lead_positions(self):
    long_mpc, m = make_mpc()
    orig = long_mpc.LongitudinalMpc.extrapolate_lead(60.0, 26.0, 0.0, 0.3)
    eff = long_mpc.LongitudinalMpc.extrapolate_lead(60.0, 30.0, 0.0, 0.3)
    idx = long_mpc.FCW_IDXS
    assert np.all(eff[idx, 0][2:] > orig[idx, 0][2:] + 0.5)

    def solution_behind(mpc, lead_pos):  # ego plan 0.1 m behind this lead trajectory everywhere in the FCW window
      mpc.x_sol[:, 0] = lead_pos[:, 0] - 0.1
      mpc.x_sol[0, 0] = 0.0

    solution_behind(m, orig)
    for _ in range(4):
      self.update(m, lead_ns(d=60.0, v=26.0), lead_v_eff=30.0)
      solution_behind(m, orig)
    assert m.crash_cnt > 2  # FCW fires against the real (reported) lead, exactly as without the override
    _, ref = make_mpc()
    solution_behind(ref, orig)
    for _ in range(4):
      self.update(ref, lead_ns(d=60.0, v=26.0))
      solution_behind(ref, orig)
    assert ref.crash_cnt == m.crash_cnt
    # a plan that only clears the effective (override) lead must still be a crash against the reported one
    _, m2 = make_mpc()
    for _ in range(4):
      solution_behind(m2, eff)
      m2.x_sol[:, 0] = np.minimum(m2.x_sol[:, 0], orig[:, 0] - 0.1)
      m2.x_sol[0, 0] = 0.0
      self.update(m2, lead_ns(d=60.0, v=26.0), lead_v_eff=30.0)
    assert m2.crash_cnt > 2

  def test_fcw_not_masked_or_invented_by_the_override(self):
    long_mpc, m = make_mpc()
    orig = long_mpc.LongitudinalMpc.extrapolate_lead(60.0, 26.0, 0.0, 0.3)
    m.x_sol[:, 0] = orig[:, 0] - 5.0  # well clear of the reported lead
    m.x_sol[0, 0] = 0.0
    self.update(m, lead_ns(d=60.0, v=26.0), lead_v_eff=30.0)
    assert m.crash_cnt == 0.0

  def test_radarstate_not_modified(self):
    _, m = make_mpc()
    lead = lead_ns(d=60.0, v=28.0)
    radar = SimpleNamespace(leadOne=lead, leadTwo=lead_ns(present=False))
    m.update(radar, personality=AGGRESSIVE, lead_v_eff=30.0)
    assert lead.vLead == 28.0 and lead.dRel == 60.0 and radar.leadOne is lead
