import numpy as np
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants

X_IDXS = np.array(ModelConstants.X_IDXS)
MIN_SPEED = 5.0           # m/s
LINE_PROB_THRESH = 0.25
CONFIRM_TIME = 1.5        # s without lane lines before engaging
MIN_ROAD_WIDTH = 5.2      # m (bidirectional 2-lane road)
RIGHT_EDGE_BUFFER = 0.7   # m minimum distance from right pavement edge
HALF_CAR_WIDTH = 1.0      # m (EV9 ~1.98m wide)
RAMP_RATE = 0.15          # m/s smooth lateral shift


class RuralRoadControl:
  def __init__(self):
    self.unmarked_time = 0.0
    self.current_offset = 0.0  # m (+ = right)

  def update(self, model_output: dict[str, np.ndarray], v_ego: float, active: bool,
             enabled: bool = False, target_bias: float = 0.4) -> float:
    if not enabled or not active or v_ego < MIN_SPEED:
      self.unmarked_time = 0.0
      self.current_offset = float(np.clip(0.0, self.current_offset - RAMP_RATE * DT_MDL, self.current_offset + RAMP_RATE * DT_MDL))
      return self._offset_to_curvature(self.current_offset, v_ego)

    probs = model_output['lane_lines_prob'][0]
    left_prob, right_prob = float(probs[1]), float(probs[2])
    if left_prob < LINE_PROB_THRESH and right_prob < LINE_PROB_THRESH:
      self.unmarked_time = min(self.unmarked_time + DT_MDL, CONFIRM_TIME + 1.0)
    else:
      self.unmarked_time = 0.0

    target_offset = 0.0
    if self.unmarked_time >= CONFIRM_TIME:
      lookahead = max(v_ego * 1.5, 12.0)
      edges = model_output['road_edges'][0, :, :, 0]
      left_y = float(np.interp(lookahead, X_IDXS, edges[0]))
      right_y = float(np.interp(lookahead, X_IDXS, edges[1]))
      road_width = right_y - left_y
      if road_width >= MIN_ROAD_WIDTH:
        max_safe_offset = max(0.0, right_y - (HALF_CAR_WIDTH + RIGHT_EDGE_BUFFER))
        edge_conf = 1.0
        if 'road_edges_stds' in model_output:
          right_std = float(model_output['road_edges_stds'][0, 1, 0, 0])
          edge_conf = float(np.interp(right_std, [0.25, 0.75], [1.0, 0.0]))
        target_offset = float(np.clip(target_bias * edge_conf, 0.0, min(0.5, max_safe_offset)))

    max_step = RAMP_RATE * DT_MDL
    self.current_offset = float(np.clip(target_offset, self.current_offset - max_step, self.current_offset + max_step))
    return self._offset_to_curvature(self.current_offset, v_ego)

  @staticmethod
  def _offset_to_curvature(offset: float, v_ego: float) -> float:
    if abs(offset) < 1e-4:
      return 0.0
    lookahead = max(v_ego * 1.5, 12.0)
    # Negative curvature steers right (+y in openpilot frame)
    return float(-2.0 * offset / (lookahead ** 2))
