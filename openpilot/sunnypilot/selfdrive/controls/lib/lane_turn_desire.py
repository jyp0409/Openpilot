"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import custom

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL

TurnDirection = custom.ModelDataV2SP.TurnDirection


def _get_float(p: Params, key: str, default: float) -> float:
  try:
    return float(p.get(key, return_default=True))
  except (TypeError, ValueError):
    return default


def load_lane_turn_config(params: Params | None = None) -> dict:
  p = params or Params()
  max_speed = _get_float(p, "LaneTurnValue", 19.0)
  hybrid_enabled = p.get_bool("HybridTurnEnabled")
  hybrid_max_speed = max(5.0, min(25.0, _get_float(p, "HybridTurnMaxSpeed", 14.5)))
  hybrid_confidence = max(0.50, min(0.95, _get_float(p, "HybridTurnConfidence", 0.75)))
  hybrid_hold_time = max(0.1, min(1.5, _get_float(p, "HybridTurnHoldTime", 0.4)))
  return {
    "max_speed_mph": max_speed,
    "hybrid_enabled": hybrid_enabled,
    "hybrid_max_speed": hybrid_max_speed,
    "hybrid_confidence": hybrid_confidence,
    "hybrid_hold_time": hybrid_hold_time,
  }


def save_lane_turn_config(cfg: dict, params: Params | None = None) -> None:
  p = params or Params()
  if "hybrid_enabled" in cfg:
    p.put_bool("HybridTurnEnabled", bool(cfg["hybrid_enabled"]))
  if "hybrid_max_speed" in cfg:
    p.put("HybridTurnMaxSpeed", max(5.0, min(25.0, float(cfg["hybrid_max_speed"]))))
  if "hybrid_confidence" in cfg:
    p.put("HybridTurnConfidence", max(0.50, min(0.95, float(cfg["hybrid_confidence"]))))
  if "hybrid_hold_time" in cfg:
    p.put("HybridTurnHoldTime", max(0.1, min(1.5, float(cfg["hybrid_hold_time"]))))


class LaneTurnController:
  def __init__(self, desire_helper):
    self.DH = desire_helper
    self.turn_direction = TurnDirection.none
    self.params = Params()
    self.param_read_counter = 0

    self.enabled = self.params.get_bool("LaneTurnDesire")
    self.lane_turn_value = 19.0 * CV.MPH_TO_MS
    self.hybrid_enabled = True
    self.hybrid_max_speed = 14.5 * CV.MPH_TO_MS
    self.hybrid_confidence = 0.75
    self.hybrid_hold_time = 0.4

    self.turn_timer = 0.0
    self.turn_latched = False
    self.last_blinker_dir = TurnDirection.none

    self.read_params()

  def read_params(self):
    self.enabled = self.params.get_bool("LaneTurnDesire")
    unit_to_ms = CV.KPH_TO_MS if self.params.get_bool("IsMetric") else CV.MPH_TO_MS
    cfg = load_lane_turn_config(self.params)
    self.lane_turn_value = cfg["max_speed_mph"] * unit_to_ms
    self.hybrid_enabled = cfg["hybrid_enabled"]
    self.hybrid_max_speed = cfg["hybrid_max_speed"] * unit_to_ms
    self.hybrid_confidence = cfg["hybrid_confidence"]
    self.hybrid_hold_time = cfg["hybrid_hold_time"]

  def update_params(self) -> None:
    if self.param_read_counter % 50 == 0:
      self.read_params()
    self.param_read_counter += 1

  def update_lane_turn(self, blindspot_left: bool, blindspot_right: bool, left_blinker: bool, right_blinker: bool, v_ego: float,
                       turn_left_prob: float = 0.0, turn_right_prob: float = 0.0,
                       steering_torque: float = 0.0, steering_pressed: bool = False, lead_blocking: bool = False) -> None:
    if left_blinker and not right_blinker:
      blinker_dir = TurnDirection.turnLeft
      blindspot = blindspot_left
      turn_prob = turn_left_prob
    elif right_blinker and not left_blinker:
      blinker_dir = TurnDirection.turnRight
      blindspot = blindspot_right
      turn_prob = turn_right_prob
    else:
      blinker_dir = TurnDirection.none
      blindspot = False
      turn_prob = 0.0

    # Reset state whenever blinker turns off or switches sides
    if blinker_dir == TurnDirection.none or blinker_dir != self.last_blinker_dir:
      self.turn_timer = 0.0
      self.turn_latched = False
      self.turn_direction = TurnDirection.none
      self.last_blinker_dir = blinker_dir
      return

    below_speed = v_ego < self.lane_turn_value
    auto_below_speed = v_ego < self.hybrid_max_speed
    nudge_confirmed = steering_pressed and (
      (blinker_dir == TurnDirection.turnLeft and steering_torque > 0) or
      (blinker_dir == TurnDirection.turnRight and steering_torque < 0)
    )

    # Hybrid trigger: model pTurn >= confidence for hold_time below hybrid_max_speed, OR light steering nudge
    if below_speed and not blindspot:
      if self.hybrid_enabled and auto_below_speed and not lead_blocking and turn_prob >= self.hybrid_confidence:
        self.turn_timer += DT_MDL
      else:
        self.turn_timer = max(0.0, self.turn_timer - DT_MDL)
      if (self.hybrid_enabled and self.turn_timer >= self.hybrid_hold_time) or nudge_confirmed:
        self.turn_latched = True
    else:
      self.turn_timer = 0.0

    if self.turn_latched and below_speed and not blindspot:
      self.turn_direction = blinker_dir
    else:
      self.turn_direction = TurnDirection.none

  def get_turn_direction(self):
    if not self.enabled:
      return TurnDirection.none
    return self.turn_direction
