"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ram HD (vision-only leads), aggressive personality only: "gap-confirmed same speed" (STE-16, Task 61).

The vision lead speed reads 2-3.5 mph low even when the lead is truly at our speed, which inflates the lead MPC's
desired distance through (v_ego^2 - v_lead^2) / (2 * COMFORT_BRAKE) (about 160-170 ft instead of 119 ft at 65 mph,
aggressive 1.25 s) and shuts the AccelBoost lead gate (the only forward push, the model's own accel is flat in the gap).
dRel itself is not biased, so when dRel has been steady the lead is at our speed whatever the reading says. This detector
watches dRel and returns a blend weight w in [0, 1]; the planner then uses

    v_lead_eff = vLead + w * (vEgo - vLead)         (only when vLead < vEgo)

as the lead speed in the lead MPC's obstacle and in the AccelBoostSP lead gate. radarState, leadTwo, the displayed lead
speed and FCW (positions) are never touched.

Confirm (all of): 3 s window with >= 80% of the samples, |dRel LS slope| <= 0.45 m/s, fit residual std <= 1 m and range
<= 3 m, slope over the last 2 s > -0.4 m/s, lead 20-120 m, vEgo >= 8 m/s, reported lead not reading > 3.6 mph slower than
ego, >= 2 s since the last release. dRel goes through a causal 0.25 s median first. The weight ramps in over 2 s.
Release, instant (w = 0): the reported lead (0.5 s filter) dropped > 1.34 m/s (3 mph) from its value at confirm or reads
> 1.8 m/s (4 mph) under ego; the 2 s dRel slope < -1.2 m/s; the lead-speed estimate (window-mean vEgo + dRel slope) fell
> 1.6 m/s below its value at confirm; out of 20-120 m or vEgo < 8 m/s; lead lost for > 0.6 s or a dRel jump > 5 m
(+ 12 m/s * dt: a lead change or cut-in; this also clears the window). Release, soft (w ramps out over 4 s): the lead-speed
estimate fell > 0.8 m/s (1.8 mph) below its value at confirm. "Gap shrinking" is judged on the lead-speed estimate, not
the raw slope, because once the boost accelerates the truck the gap closes by the truck's own doing.
"""
from collections import deque

import numpy as np

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL

AGGRESSIVE = log.LongitudinalPersonality.aggressive

WINDOW = 3.0  # s, confirm window
MIN_FRAC = 0.8  # of the nominal samples in the window
SLOPE_IN = 0.45  # m/s, |dRel slope| to confirm (1 mph)
RESID_STD_MAX = 1.0  # m
RESID_RANGE_MAX = 3.0  # m
SLOPE_2S_IN = -0.4  # m/s, last-2 s slope must be above this to confirm
D_MIN, D_MAX = 20.0, 120.0  # m
V_MIN = 8.0  # m/s
MEDIAN_T = 0.25  # s, causal dRel median
JUMP, JUMP_PER_S = 5.0, 12.0  # m: dRel step that means a lead change / cut-in is JUMP + JUMP_PER_S * dt
LOST_T = 0.6  # s without a lead sample
DWELL = 2.0  # s after a release before a new confirm
SLOPE_WIN = 2.0  # s, release slope window
SLOPE_HARD = 1.2  # m/s closing over SLOPE_WIN: instant release
LEAD_DROP = 0.8  # m/s: lead-speed estimate below its value at confirm: soft release (instant at twice that)
READ_DROP = 1.34  # m/s: reported lead dropped from its value at confirm: instant release
READ_SLOW_ABS = 1.8  # m/s: reported lead slower than ego: instant release (confirm needs < 0.9 of it)
READ_TAU = 0.5  # s, filter on the reported lead speed
RAMP_UP, RAMP_DOWN = 2.0, 4.0  # s


class FollowGapDetector:
  """Streaming detector. step(t, d_rel or None, v_ego, v_lead, active) -> confirmed. .w is the blend weight (0..1)."""

  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.rate = 1.0 / dt
    self.releases: dict[str, int] = {}
    self.last: tuple[float, float] | None = None
    self.t_rel = -1e9
    self.confirmed = False
    self.w = 0.0
    self.clear()

  def clear(self):
    self.raw: deque = deque()
    self.bt: deque = deque()
    self.bd: deque = deque()
    self.bv: deque = deque()
    self.confirmed = False
    self.w = 0.0
    self.fast = True
    self.v_ref: float | None = None
    self.vr_ref: float | None = None
    self.vrep_f: float | None = None
    self.slow_f: float | None = None

  def reset(self):
    self.clear()
    self.last = None

  def _instant(self, v_ego, d_rel, s1, vhat1):
    """The reason for an instant (w = 0) release, or None."""
    if not np.isnan(vhat1) and self.v_ref is not None and vhat1 < self.v_ref - 2 * LEAD_DROP:
      return 'lead_slowing'
    if not np.isnan(s1) and s1 < -SLOPE_HARD:
      return 'closing_hard'
    if (self.vr_ref is not None and self.vr_ref - self.vrep_f > READ_DROP) or self.slow_f > READ_SLOW_ABS:
      return 'reads_slow'
    if v_ego < V_MIN or d_rel < D_MIN or d_rel > D_MAX:
      return 'range'
    return None

  def step(self, t: float, d_rel: float | None, v_ego: float, v_lead: float, active: bool = True) -> bool:
    if d_rel is None or not active or not np.isfinite(d_rel):
      self.reset()
      return False
    if self.last is not None and (t - self.last[0] > LOST_T or abs(d_rel - self.last[1]) > JUMP + JUMP_PER_S * (t - self.last[0])):
      self.clear()
      self.releases['jump'] = self.releases.get('jump', 0) + 1
    self.last = (t, d_rel)

    self.raw.append((t, d_rel))
    while self.raw and t - self.raw[0][0] > MEDIAN_T:
      self.raw.popleft()
    self.bt.append(t)
    self.bd.append(float(np.median([x[1] for x in self.raw])))
    self.bv.append(v_ego)
    while self.bt and t - self.bt[0] > WINDOW:
      self.bt.popleft()
      self.bd.popleft()
      self.bv.popleft()

    k = min(1.0, self.dt / READ_TAU)
    slow = v_ego - v_lead
    self.vrep_f = v_lead if self.vrep_f is None else self.vrep_f + (v_lead - self.vrep_f) * k
    self.slow_f = slow if self.slow_f is None else self.slow_f + (slow - self.slow_f) * k

    tt = np.array(self.bt)
    dd = np.array(self.bd)
    vb = np.array(self.bv)
    have = (tt[-1] - tt[0]) >= 0.8 * WINDOW and len(tt) >= MIN_FRAC * WINDOW * self.rate
    m1 = tt >= t - SLOPE_WIN
    s1 = np.nan
    if m1.sum() >= max(3, int(0.6 * SLOPE_WIN * self.rate)):
      s1 = float(np.polyfit(tt[m1] - t, dd[m1], 1)[0])
    s3 = rr = rs = np.nan
    if have:
      p = np.polyfit(tt - t, dd, 1)
      s3 = float(p[0])
      res = dd - np.polyval(p, tt - t)
      rr, rs = float(np.ptp(res)), float(res.std())
    # lead-speed estimate = window-mean ego speed + dRel slope (ego acceleration cannot fake a slow lead)
    vhat3 = float(vb.mean() + s3) if have else np.nan
    vhat1 = float(vb[m1].mean() + s1) if not np.isnan(s1) else np.nan

    # the instant rules apply while confirmed AND while a soft release is still ramping out
    instant = self._instant(v_ego, d_rel, s1, vhat1)
    if self.confirmed:
      r, hard = instant, True
      if r is None and not np.isnan(vhat1) and self.v_ref is not None and vhat1 < self.v_ref - LEAD_DROP:
        r, hard = 'lead_slowing', False  # soft: ramp out over RAMP_DOWN
      if r:
        self.confirmed = False
        self.t_rel = t
        self.fast = hard
        self.releases[r] = self.releases.get(r, 0) + 1
    elif self.w > 0.0 and not self.fast and instant:
      self.fast = True
      self.releases['ramp_out_' + instant] = self.releases.get('ramp_out_' + instant, 0) + 1
    if not self.confirmed:
      if (have and abs(s3) <= SLOPE_IN and rr <= RESID_RANGE_MAX and rs <= RESID_STD_MAX and (np.isnan(s1) or s1 > SLOPE_2S_IN) and
              self.slow_f <= READ_SLOW_ABS * 0.9 and D_MIN <= d_rel <= D_MAX and v_ego >= V_MIN and t - self.t_rel >= DWELL):
        self.confirmed = True
        self.v_ref = vhat3
        self.vr_ref = self.vrep_f

    if self.confirmed:
      self.w = min(1.0, self.w + self.dt / RAMP_UP)
      self.fast = False
    else:
      self.w = 0.0 if self.fast else max(0.0, self.w - self.dt / RAMP_DOWN)
    return self.confirmed


class FollowGapConfirm:
  """Planner glue. update(sm) -> v_lead_eff, or None when nothing applies (then everything is exactly as before)."""

  def __init__(self, enabled_platform: bool):
    self.platform = bool(enabled_platform)  # is_ram_hd_long(CP)
    self.det = FollowGapDetector()
    self.last_t: float | None = None
    self.clock = 0.0
    self.w = 0.0
    self.v_lead_eff: float | None = None

  def _time(self, sm) -> float:
    try:
      return float(sm.logMonoTime['radarState']) * 1e-9
    except (AttributeError, KeyError, TypeError):
      self.clock += DT_MDL
      return self.clock

  def update(self, sm) -> float | None:
    if not self.platform:
      return None
    lead = sm['radarState'].leadOne
    engaged = bool(sm['selfdriveState'].enabled and sm['carControl'].longActive)
    active = engaged and sm['selfdriveState'].personality == AGGRESSIVE and bool(lead.present)
    t = self._time(sm)
    v_ego = float(sm['carState'].vEgo)
    if active:
      if self.last_t is not None and t <= self.last_t:  # no new radarState this cycle: keep the last answer
        return self.v_lead_eff
      self.last_t = t
      self.det.step(t, float(lead.dRel), v_ego, float(lead.vLead), True)
    else:
      self.last_t = None
      self.det.step(t, None, v_ego, 0.0, False)
    self.w = self.det.w
    v_lead = float(lead.vLead)
    self.v_lead_eff = v_lead + self.w * (v_ego - v_lead) if (active and self.w > 0.0 and v_lead < v_ego) else None
    return self.v_lead_eff
