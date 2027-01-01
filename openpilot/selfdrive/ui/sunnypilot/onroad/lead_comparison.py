import math
import time

import raylib_nb as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.onroad.hud_renderer import COLORS
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

RADAR_TRACK_ID = 1
RADAR_TO_CAMERA = 1.52
STALE_S = 1.0


def comparison_data(state, now):
  sm = state.sm

  def fresh(service):
    return (state.received_since_started(service) and bool(sm.valid[service]) and
            0 <= now - sm.recv_time[service] <= STALE_S)

  def finite_pair(d, v):
    if math.isfinite(d) and math.isfinite(v):
      return max(0.0, float(d)), max(0.0, float(v))
    return None

  radar = camera = None
  source = None
  if fresh('carState'):
    v_ego = float(sm['carState'].vEgo)
    if fresh('radarTracks'):
      for point in sm['radarTracks'].points:
        if point.trackId == RADAR_TRACK_ID:
          radar = finite_pair(float(point.dRel), v_ego + float(point.vRel))
          break
    if fresh('modelV2'):
      model = sm['modelV2']
      if len(model.leadsV3):
        lead = model.leadsV3[0]
        if lead.prob > 0.5 and len(lead.x) and len(lead.v):
          model_v = float(model.velocity.x[0]) if len(model.velocity.x) else v_ego
          camera = finite_pair(float(lead.x[0]) - RADAR_TO_CAMERA,
                               v_ego + float(lead.v[0]) - model_v)
  if fresh('radarState'):
    lead = sm['radarState'].leadOne
    if lead.present:
      source = 'radar' if lead.radar else 'camera'
  return radar, camera, source


def format_values(values, metric):
  if values is None:
    return '', ''
  d, v = values
  if metric:
    return f'{d:.1f} m', f'{round(v * 3.6)} km/h'
  return f'{round(d * 3.28084)} ft', f'{round(v * 2.236936)} mph'


class LeadComparisonRenderer:
  """Read-only comparison of the Ram HD radar and camera leads."""

  def __init__(self):
    self.font = gui_app.font(FontWeight.SEMI_BOLD)
    self.error_logged = False

  def render(self, rect: rl.Rectangle) -> None:
    try:
      if ui_state.CP is None or ui_state.CP.carFingerprint != 'RAM_HD_5TH_GEN':
        return
      radar, camera, source = comparison_data(ui_state, time.monotonic())
      if radar is None and camera is None:
        return

      x, y = rect.x + 60, rect.y + 440
      width, height = 680, 184
      rl.draw_rectangle_rounded(rl.Rectangle(x, y, width, height), 0.15, 10, COLORS.BLACK_TRANSLUCENT)

      for i, (name, key, values) in enumerate((('Radar', 'radar', radar), ('Camera', 'camera', camera))):
        row_y = y + 15 + i * 58
        color = COLORS.ENGAGED if source == key else COLORS.WHITE
        distance, speed = format_values(values, ui_state.is_metric)
        for offset, text in ((20, name), (220, distance), (440, speed)):
          rl.draw_text_ex(self.font, text, rl.Vector2(x + offset, row_y), 38, 0, color)

      tag = f'Lead source: {source}' if source else 'Lead source: none'
      tag_size = measure_text_cached(self.font, tag, 30).x
      rl.draw_text_ex(self.font, tag, rl.Vector2(x + width - tag_size - 20, y + 137), 30, 0, COLORS.WHITE_TRANSLUCENT)
    except Exception:
      if not self.error_logged:
        cloudlog.exception('Ram HD lead comparison display failed')
        self.error_logged = True
