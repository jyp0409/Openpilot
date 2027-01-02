import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget


class StoppedTrafficBar(Widget):
  def __init__(self):
    super().__init__()
    self._urgency_filter = FirstOrderFilter(0.0, 0.2, 1 / gui_app.target_fps)

  def _compute_urgency(self) -> float:
    sm = ui_state.sm
    if not sm.alive['carState'] or not sm.alive['modelV2']:
      return 0.0

    car_state = sm['carState']
    if not car_state.cruiseState.enabled or car_state.brakePressed:
      return 0.0

    v_ego = car_state.vEgo
    a_ego = car_state.aEgo
    # Skip low-speed stop-and-go (<10 mph) or if car/stock radar is already braking
    if v_ego < 4.5 or a_ego < -0.8:
      return 0.0

    # If stock radar already has a lock and is actively slowing down, yield to it
    if sm.alive.get('radarState', False):
      lead_one = sm['radarState'].leadOne
      if lead_one.status and a_ego < -0.4:
        return 0.0

    model = sm['modelV2']
    urgency = 0.0

    # 1. Stopped or much slower in-lane lead ahead (early warning before stock radar reacts)
    leads = model.leadsV3
    lead_prob = leads[0].prob if len(leads) > 0 else 0.0
    if lead_prob > 0.5 and len(leads[0].x) > 0 and len(leads[0].y) > 0 and len(leads[0].v) > 0:
      x_lead = leads[0].x[0]
      y_lead = leads[0].y[0]
      v_lead = leads[0].v[0]
      closing = v_ego - v_lead
      if abs(y_lead) < 2.2 and 12.0 < x_lead < 130.0 and closing > 2.5 and v_lead < max(5.0, v_ego * 0.45):
        ttc = x_lead / closing
        if ttc < 7.5:
          urgency = max(urgency, min(1.0, (7.5 - ttc) / 5.0))

    # 2. Scarab 10s velocity plan predicting sustained slowdown
    vel_x = model.velocity.x
    if lead_prob > 0.35 and len(vel_x) >= 25:
      min_plan_v = min(vel_x[10:25])
      drop = v_ego - min_plan_v
      if drop > 6.0:
        urgency = max(urgency, min(1.0, (drop - 6.0) / 8.0))

    return urgency

  def _render(self, rect: rl.Rectangle) -> None:
    try:
      urgency = self._urgency_filter.update(self._compute_urgency())
    except Exception:
      return

    if urgency < 0.08:
      return

    bar_w = int(rect.width * 0.65)
    bar_h = 10
    bar_x = int(rect.x + (rect.width - bar_w) / 2)
    bar_y = int(rect.y + 8)

    # Background track
    rl.draw_rectangle(bar_x, bar_y, bar_w, bar_h, rl.Color(0, 0, 0, 150))

    # Center-out urgency fill (amber -> red)
    fill_w = max(8, int(bar_w * urgency))
    fill_x = int(rect.x + (rect.width - fill_w) / 2)
    g = int(max(30, 180 * (1.0 - urgency)))
    color = rl.Color(255, g, 20, int(min(255, 160 + 95 * urgency)))
    rl.draw_rectangle(fill_x, bar_y, fill_w, bar_h, color)
