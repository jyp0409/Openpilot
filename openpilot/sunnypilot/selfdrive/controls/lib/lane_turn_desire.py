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


def load_lane_turn_config(params: Params | None = None) -> dict:
  p = params or Params()
  try:
    max_speed = float(p.get("LaneTurnValue", return_default=True))
  except (TypeError, ValueError):
    max_speed = 19.0
  try:
    delay = float(p.get("LaneTurnDelay", return_default=True))
  except (TypeError, ValueError):
    delay = 2.0
  delay = max(0.5, min(5.0, round(delay * 2.0) / 2.0))
  start_below_speed = p.get_bool("LaneTurnStartBelowSpeed")
  return {
    "max_speed_mph": max_speed,
    "delay_sec": delay,
    "start_below_speed": start_below_speed,
  }


def save_lane_turn_config(cfg: dict, params: Params | None = None) -> None:
  p = params or Params()
  if "delay_sec" in cfg:
    delay = max(0.5, min(5.0, round(float(cfg["delay_sec"]) * 2.0) / 2.0))
    p.put("LaneTurnDelay", delay)
  if "start_below_speed" in cfg:
    p.put_bool("LaneTurnStartBelowSpeed", bool(cfg["start_below_speed"]))


class LaneTurnController:
  def __init__(self, desire_helper):
    self.DH = desire_helper
    self.turn_direction = TurnDirection.none
    self.params = Params()
    self.param_read_counter = 0

    self.enabled = self.params.get_bool("LaneTurnDesire")
    self.lane_turn_value = 19.0 * CV.MPH_TO_MS
    self.delay_sec = 2.0
    self.start_below_speed = True

    self.turn_timer = 0.0
    self.turn_latched = False
    self.last_blinker_dir = TurnDirection.none

    self.read_params()

  def read_params(self):
    self.enabled = self.params.get_bool("LaneTurnDesire")
    unit_to_ms = CV.KPH_TO_MS if self.params.get_bool("IsMetric") else CV.MPH_TO_MS
    cfg = load_lane_turn_config(self.params)
    self.lane_turn_value = cfg["max_speed_mph"] * unit_to_ms
    self.delay_sec = cfg["delay_sec"]
    self.start_below_speed = cfg["start_below_speed"]

  def update_params(self) -> None:
    if self.param_read_counter % 50 == 0:
      self.read_params()
    self.param_read_counter += 1

  def update_lane_turn(self, blindspot_left: bool, blindspot_right: bool, left_blinker: bool, right_blinker: bool, v_ego: float,
                       turn_left_prob: float = 0.0, turn_right_prob: float = 0.0,
                       steering_torque: float = 0.0, steering_pressed: bool = False) -> None:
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
    nudge_confirmed = steering_pressed and (
      (blinker_dir == TurnDirection.turnLeft and steering_torque > 0) or
      (blinker_dir == TurnDirection.turnRight and steering_torque < 0)
    )

    # Hybrid trigger: model desirePrediction >= 0.60 for 0.2s, OR light steering nudge in blinker direction
    if below_speed and not blindspot:
      if turn_prob >= 0.60:
        self.turn_timer += DT_MDL
      else:
        self.turn_timer = max(0.0, self.turn_timer - DT_MDL)
      if self.turn_timer >= 0.2 or nudge_confirmed:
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
