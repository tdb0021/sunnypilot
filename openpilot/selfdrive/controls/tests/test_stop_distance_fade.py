import numpy as np
from types import SimpleNamespace
from openpilot.common.test import OpenpilotTestCase

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (LongitudinalMpc, T_IDXS, STOP_DISTANCE, RAM_HD_STOP_DISTANCE, STOP_DISTANCE_FADE_V, LEAD_DANGER_FACTOR,
                                                                            get_T_FOLLOW, get_safe_obstacle_distance, get_stop_distance,
                                                                            get_stop_distance_params)

PERSONALITIES = [log.LongitudinalPersonality.aggressive, log.LongitudinalPersonality.standard, log.LongitudinalPersonality.relaxed]
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]


def lead(x, v, a=0.0, present=True):
  return SimpleNamespace(present=present, dRel=x, vLead=v, aLeadK=a, aLeadTau=1.5, modelProb=1.0, status=present)


def simulate(fade, personality, v0, gap0, lead_speed, t_end, lag=0.3):
  """Closed loop of the real MPC (no messaging) and a first order actuator. Returns (gap, v_ego, a_ego) arrays."""
  mpc = LongitudinalMpc(DT_MDL)
  mpc.fade_stop_distance = fade
  mpc.reset()
  v, a, a_tgt, gap = v0, 0.0, 0.0, gap0
  out = []
  for i in range(int(t_end / DT_MDL)):
    t = i * DT_MDL
    v_l = lead_speed(t)
    rs = SimpleNamespace(leadOne=lead(gap, v_l, (lead_speed(t + DT_MDL) - v_l) / DT_MDL), leadTwo=lead(0., 0., present=False))
    mpc.set_weights(not (v < 0.05 and v_l < 0.05), personality=personality)
    mpc.set_cur_state(v, a_tgt)
    mpc.update(None, rs, personality=personality)  # no model leads: radar-only trajectory (the pre-Chronos behavior)
    vt = np.interp(CONTROL_N_T_IDX, T_IDXS, mpc.v_solution)
    at = np.interp(CONTROL_N_T_IDX, T_IDXS, mpc.a_solution)
    a_tgt = float(np.clip(get_accel_from_plan(vt, at, CONTROL_N_T_IDX, action_t=0.2 + DT_MDL), -3.5, 2.0))
    out.append((gap, v, a))
    a += (a_tgt - a) * DT_MDL / lag
    v = max(0.0, v + a * DT_MDL)
    gap += (v_l - v) * DT_MDL
  return np.array(out).T


class TestStopDistanceFade(OpenpilotTestCase):
  def test_fade_shape(self):
    v0, v1 = STOP_DISTANCE_FADE_V
    assert get_stop_distance(0.0, stop_distance=RAM_HD_STOP_DISTANCE) == RAM_HD_STOP_DISTANCE
    assert get_stop_distance(v0, stop_distance=RAM_HD_STOP_DISTANCE) == RAM_HD_STOP_DISTANCE
    assert get_stop_distance(v1, stop_distance=RAM_HD_STOP_DISTANCE) == 0.0
    assert get_stop_distance(40.0, stop_distance=RAM_HD_STOP_DISTANCE) == 0.0
    assert abs(get_stop_distance((v0 + v1) / 2, stop_distance=RAM_HD_STOP_DISTANCE) - RAM_HD_STOP_DISTANCE / 2) < 1e-9
    # a stopped lead keeps the full distance at any ego speed, and a stopped ego with any lead speed
    assert get_stop_distance(30.0, 0.0, stop_distance=RAM_HD_STOP_DISTANCE) == RAM_HD_STOP_DISTANCE
    assert get_stop_distance(0.0, 30.0, stop_distance=RAM_HD_STOP_DISTANCE) == RAM_HD_STOP_DISTANCE
    # non-Ram-HD helper default stays the compiled 6 m
    assert get_stop_distance(0.0) == STOP_DISTANCE
    v = np.linspace(0, 20, 2001)
    sd = get_stop_distance(v, v, stop_distance=RAM_HD_STOP_DISTANCE)
    assert np.all(np.diff(sd) <= 1e-12)  # never grows with speed
    assert np.max(np.abs(np.diff(sd))) < 0.01 * RAM_HD_STOP_DISTANCE  # continuous

  def test_desired_distance_monotonic_in_speed(self):
    # moving lead: the effective desired distance (ego == lead speed) must not shrink as speed rises (2 m/s up)
    v = np.linspace(STOP_DISTANCE_FADE_V[0], 40, 4000)
    for p in PERSONALITIES:
      d = get_safe_obstacle_distance(v, get_T_FOLLOW(p), get_stop_distance(v, v, stop_distance=RAM_HD_STOP_DISTANCE))
      assert np.all(np.diff(d) > 0), p

  def test_params_reproduce_effective_distance(self):
    # The compiled solver computes desired = S + STOP_DISTANCE and danger = LEAD_DANGER_FACTOR * desired from x_obstacle.
    # With the shift and factor the same expressions must equal the faded distance and its danger limit.
    for p in PERSONALITIES:
      t_follow = get_T_FOLLOW(p)
      for v_ego in (0.0, 1.0, 2.0, 3.0, 4.5, 5.0, 12.0, 30.0):
        for v_lead in (0.0, 1.0, 3.0, 5.0, 25.0):
          shift, factor = get_stop_distance_params(np.array([v_ego]), np.array([v_lead]), t_follow, stop_distance=RAM_HD_STOP_DISTANCE)
          sd = get_stop_distance(v_ego, v_lead, stop_distance=RAM_HD_STOP_DISTANCE)
          x_obs = 80.0
          s = get_safe_obstacle_distance(v_ego, t_follow, 0.0)
          gap_error = (x_obs + shift[0]) - (s + STOP_DISTANCE)
          assert abs(gap_error - (x_obs - (s + sd))) < 1e-9
          danger = (x_obs + shift[0]) - factor[0] * (s + STOP_DISTANCE)
          assert abs(danger - (x_obs - LEAD_DANGER_FACTOR * (s + sd))) < 1e-9
    # Ram HD stop keeps 4.5 m, so the compiled 6 m solver is shifted by 1.5 m. Danger stays 0.75 of the faded distance.
    shift, factor = get_stop_distance_params(np.array([0.0, 30.0]), np.array([0.0, 0.0]), 1.45, stop_distance=RAM_HD_STOP_DISTANCE)
    assert np.allclose(shift, STOP_DISTANCE - RAM_HD_STOP_DISTANCE)
    s = get_safe_obstacle_distance(np.array([0.0, 30.0]), 1.45, 0.0)
    assert np.allclose(factor * (s + STOP_DISTANCE) - shift, LEAD_DANGER_FACTOR * (s + RAM_HD_STOP_DISTANCE))
    # non-Ram-HD params, if asked for the compiled distance, do not shift at a stop
    shift0, factor0 = get_stop_distance_params(np.array([0.0]), np.array([0.0]), 1.45)
    assert np.all(shift0 == 0.0) and np.allclose(factor0, LEAD_DANGER_FACTOR)

  def test_off_by_default(self):
    assert LongitudinalMpc(DT_MDL).fade_stop_distance is False

  def test_follow_distance_at_speed(self):
    # the steady state gap behind a lead at constant speed drops by the stop distance with the fade, and is unchanged without it
    for p in PERSONALITIES:
      t_follow = get_T_FOLLOW(p)
      for v in (9.0, 13.4, 20.0, 27.0):
        gaps = {}
        for fade in (False, True):
          gap, _, _ = simulate(fade, p, v, 100.0, lambda t, v=v: v, 100.0)
          gaps[fade] = gap[-1]
        assert abs(gaps[False] - (t_follow * v + STOP_DISTANCE)) < 0.2 * (t_follow * v) + 1.0, (p, v, gaps)
        assert abs(gaps[True] - t_follow * v) < 0.2 * (t_follow * v) + 1.0, (p, v, gaps)
        assert 0.7 * STOP_DISTANCE < gaps[False] - gaps[True] < 1.3 * STOP_DISTANCE, (p, v, gaps)

  def test_stop_behind_stopped_lead_uses_ram_hd_gap(self):
    # approaching a stopped lead: Ram HD comes to rest near 4.5 m. Non-Ram-HD stays near the compiled 6 m.
    for p in PERSONALITIES:
      for v0, gap0 in ((9.0, 60.0), (20.0, 140.0)):
        old = simulate(False, p, v0, gap0, lambda t: 0.0, 40.0)
        new = simulate(True, p, v0, gap0, lambda t: 0.0, 40.0)
        assert abs(old[0][-1] - STOP_DISTANCE) < 1.5, (p, v0, old[0][-1])
        assert abs(new[0][-1] - RAM_HD_STOP_DISTANCE) < 1.5, (p, v0, new[0][-1])
        assert new[0][-1] < old[0][-1] - 0.5, (p, v0, old[0][-1], new[0][-1])

  def test_launch_from_stop_barely_changed(self):
    # lead pulls away from a stop. Below 1 m/s the commanded launch matches the old behavior to within 0.06 m/s^2
    # (the MPC only sees the smaller distance at its later nodes); above that the ego follows the smaller gap a bit tighter.
    for p in PERSONALITIES:
      lead_speed = lambda t: min(max(t - 2.0, 0.0) * 1.0, 12.0)  # noqa: E731
      old = simulate(False, p, 0.0, 6.5, lead_speed, 8.0)
      new = simulate(True, p, 0.0, 6.5, lead_speed, 8.0)
      first = np.argmax(old[1] > 1.0)
      assert first > 0
      np.testing.assert_allclose(new[2, :first], old[2, :first], atol=0.06)
      np.testing.assert_allclose(new[0, :first], old[0, :first], atol=0.02)
