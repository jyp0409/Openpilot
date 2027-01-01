"""Bounded offroad auto-tuner for HybridTurn* parameters."""
import glob
import json
import os
import time
from pathlib import Path
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.tools.lib.logreader import LogReader

STATE_FILE = Path("/data/params/d/HybridTurnTunerState.json")
BOUNDS = {
  "HybridTurnConfidence": (0.60, 0.88, 0.02),
  "HybridTurnMaxSpeed": (10.0, 17.5, 0.5),
  "HybridTurnHoldTime": (0.25, 0.70, 0.05),
}


def _load_state() -> dict:
  try:
    return json.loads(STATE_FILE.read_text())
  except Exception:
    return {"last_route": ""}


def _save_state(state: dict) -> None:
  try:
    STATE_FILE.write_text(json.dumps(state))
  except Exception:
    pass


def _latest_route() -> tuple[str, list[str]]:
  dirs = glob.glob("/data/media/0/realdata/*--*--*")
  routes: dict[str, list[tuple[int, str]]] = {}
  for d in dirs:
    parts = os.path.basename(d).split("--")
    if len(parts) == 3 and parts[2].isdigit():
      routes.setdefault(f"{parts[0]}--{parts[1]}", []).append((int(parts[2]), d))
  if not routes:
    return "", []
  r = sorted(routes.keys())[-1]
  return r, [d for _, d in sorted(routes[r])]


def tune_once(params: Params) -> None:
  if not params.get_bool("HybridTurnAutoTune") or not params.get_bool("HybridTurnEnabled"):
    return
  route, segs = _latest_route()
  if not route:
    return
  state = _load_state()
  if state.get("last_route") == route:
    return

  conf = float(params.get("HybridTurnConfidence", return_default=True) or 0.75)
  max_spd_mph = float(params.get("HybridTurnMaxSpeed", return_default=True) or 14.5)
  hold_t = float(params.get("HybridTurnHoldTime", return_default=True) or 0.4)
  max_spd_ms = max_spd_mph * CV.MPH_TO_MS

  too_early = 0
  too_hesitant = 0
  last_cs, last_td = None, "none"
  last_p = (0.0, 0.0)
  commit_t, commit_dir = -1.0, 0
  counted_commit = False
  last_nudge_t = -10.0

  for seg_dir in segs:
    rlogs = glob.glob(f"{seg_dir}/rlog*")
    if not rlogs:
      continue
    try:
      for m in LogReader(rlogs[0]):
        w = m.which()
        t = m.logMonoTime * 1e-9
        if w == "carState":
          last_cs = m.carState
        elif w == "modelDataV2SP":
          td = str(m.modelDataV2SP.laneTurnDirection)
          if td != "none" and last_td == "none":
            commit_t = t
            commit_dir = 1 if td == "turnLeft" else -1
            counted_commit = False
          last_td = td
        elif w == "modelV2":
          dp = list(m.modelV2.meta.desirePrediction)
          if len(dp) > 2:
            last_p = (dp[1], dp[2])
          if last_cs is None:
            continue
          if not counted_commit and commit_dir != 0 and 0.0 <= (t - commit_t) <= 1.5:
            if last_cs.steeringPressed and (last_cs.steeringTorque * commit_dir < -20.0):
              too_early += 1
              counted_commit = True
          if last_td == "none" and last_cs.vEgo < max_spd_ms and (t - last_nudge_t) > 5.0:
            if last_cs.leftBlinker and not last_cs.rightBlinker and 0.50 <= last_p[0] < conf:
              if last_cs.steeringPressed and last_cs.steeringTorque > 20.0:
                too_hesitant += 1
                last_nudge_t = t
            elif last_cs.rightBlinker and not last_cs.leftBlinker and 0.50 <= last_p[1] < conf:
              if last_cs.steeringPressed and last_cs.steeringTorque < -20.0:
                too_hesitant += 1
                last_nudge_t = t
    except Exception:
      continue

  net = too_hesitant - too_early
  if net < 0:
    conf = min(BOUNDS["HybridTurnConfidence"][1], round(conf + BOUNDS["HybridTurnConfidence"][2], 2))
    max_spd_mph = max(BOUNDS["HybridTurnMaxSpeed"][0], round(max_spd_mph - BOUNDS["HybridTurnMaxSpeed"][2], 1))
  elif net > 0:
    conf = max(BOUNDS["HybridTurnConfidence"][0], round(conf - BOUNDS["HybridTurnConfidence"][2], 2))
    hold_t = max(BOUNDS["HybridTurnHoldTime"][0], round(hold_t - BOUNDS["HybridTurnHoldTime"][2], 2))

  if net != 0:
    params.put("HybridTurnConfidence", str(conf))
    params.put("HybridTurnMaxSpeed", str(max_spd_mph))
    params.put("HybridTurnHoldTime", str(hold_t))

  state["last_route"] = route
  _save_state(state)


def main() -> None:
  params = Params()
  while True:
    tune_once(params)
    time.sleep(60)


if __name__ == "__main__":
  main()
