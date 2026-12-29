import numpy as np
from openpilot.common.test import OpenpilotTestCase

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, get_cruise_accel
from openpilot.sunnypilot.selfdrive.controls.lib.no_lead_buffer import CRUISE_V_EGO_RC, NO_LEAD_BUFFER

V_SET = 34.5  # m/s, 77 mph


def cruise_law(v, v_cruise, smooth, a0=0.0):
  """Planner plain-cruise rule over a vEgo trace, with the Ram HD filter (initialised to v[0] like a reset) or raw."""
  f = FirstOrderFilter(v[0], CRUISE_V_EGO_RC, DT_MDL)
  a, out = a0, []
  for i, v_ego in enumerate(v):
    vc = v_cruise[i] if np.ndim(v_cruise) else v_cruise
    # a_target_prev tracks a_cruise here so the check is the vEgo filter, not the upstream jerk bound
    a = get_cruise_accel(vc, v_ego, a, a, DT_MDL, A_CRUISE_MIN, f.update(v_ego) if smooth else None)
    out.append(a)
  return np.array(out)


class TestCruiseVEgoFilter(OpenpilotTestCase):
  def test_default_is_unchanged(self):
    for v_cruise, v_ego, a_prev in [(30., 29., 0.), (30., 31., -0.2), (30., 10., 0.5), (5., 30., 0.)]:
      assert get_cruise_accel(v_cruise, v_ego, a_prev, a_prev, DT_MDL) == get_cruise_accel(v_cruise, v_ego, a_prev, a_prev, DT_MDL, A_CRUISE_MIN, None)
      assert get_cruise_accel(v_cruise, v_ego, a_prev, a_prev, DT_MDL) == get_cruise_accel(v_cruise, v_ego, a_prev, a_prev, DT_MDL, A_CRUISE_MIN, v_ego)

  def test_error_uses_filtered_speed_jerk_uses_raw(self):
    # the error comes from v_ego_error, then the release clip law. The jerk limit still uses raw v_ego.
    a = get_cruise_accel(30., 29., 0.0, 0.0, 1.0, A_CRUISE_MIN, 29.9)
    j = float(np.interp(29., [0., 10.0, 25., 40.], [1.6, 1.2, 0.8, 0.6]))
    assert abs(a - min(0.1, j * 1.0)) < 1e-9
    a = get_cruise_accel(30., 40., 0.0, 0.0, DT_MDL, A_CRUISE_MIN, 20.)
    assert abs(a - 0.6 * DT_MDL) < 1e-9  # j_cruise at 40 m/s (0.6), not at 20 m/s

  def test_time_constant(self):
    assert CRUISE_V_EGO_RC == 0.3

  def test_driveline_ripple_is_cut(self):
    # 1.2 Hz, 0.1 m/s wheel-speed ripple at set speed: the cruise-law accel ripple at least halves
    t = np.arange(0, 20, DT_MDL)
    v = V_SET + 0.1 * np.sin(2 * np.pi * 1.2 * t)
    raw = cruise_law(v, V_SET, False)[100:]
    smooth = cruise_law(v, V_SET, True)[100:]
    assert np.std(smooth) < 0.5 * np.std(raw)
    assert abs(np.mean(smooth)) < 0.005  # no bias

  def test_reset_has_no_step(self):
    # engaged at a steady speed below or above the set speed: the first output is the raw cruise law's first output
    for v0 in (V_SET - 3., V_SET, V_SET + 1.):
      v = np.full(50, v0)
      assert np.allclose(cruise_law(v, V_SET, True), cruise_law(v, V_SET, False))

  def test_set_speed_change_has_no_step(self):
    # a set-speed change at steady speed: identical to the raw rule (the filter only sees vEgo)
    v = np.full(200, 30.)
    v_cruise = np.where(np.arange(200) < 50, 30., 32.2)
    assert np.allclose(cruise_law(v, v_cruise, True), cruise_law(v, v_cruise, False))

  def test_approach_not_slower_overshoot_inside_buffer(self):
    # closed loop with a rigid-body truck and 0.3 s accel lag, 5 mph set-speed bump. The filter lag adds some
    # overshoot on a big bump (about +1 mph in this model), which must stay inside the no-lead buffer (no braking).
    def run(smooth):
      f = FirstOrderFilter(30., CRUISE_V_EGO_RC, DT_MDL)
      v, a_act, a_cmd, vs = 30., 0., 0., []
      for _ in range(int(30 / DT_MDL)):
        a_cmd = get_cruise_accel(32.2, v, a_cmd, a_cmd, DT_MDL, A_CRUISE_MIN, f.update(v) if smooth else None)
        a_act += (a_cmd - a_act) * DT_MDL / 0.3
        v += a_act * DT_MDL
        vs.append(v)
      return np.array(vs)
    def t90(vs):
      return np.argmax(vs >= 30. + 0.9 * 2.2) * DT_MDL
    raw, smooth = run(False), run(True)
    assert t90(smooth) <= t90(raw) + 0.1
    assert np.max(smooth) - 32.2 < NO_LEAD_BUFFER
