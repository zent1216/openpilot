"""Small, display-only geometry payload. Never feeds vehicle control."""
import math


def fresh(sm, service: str, now: float, max_age: float = 1.0) -> bool:
  try:
    age = now - sm.logMonoTime[service] / 1e9
    return bool(sm.seen[service] and sm.alive[service] and sm.valid[service] and 0 <= age <= max_age)
  except (AttributeError, KeyError, TypeError):
    return False


def points(line) -> list[list[float]]:
  """Keep ordered, finite coordinates in metres; model y is positive to the left."""
  result = []
  for x, y in zip(line.x, line.y):
    if math.isfinite(x) and math.isfinite(y) and 0 <= x <= 110 and abs(y) <= 30:
      if not result or x > result[-1][0]:
        result.append([round(x, 2), round(y, 3)])
    if len(result) >= 33:
      break
  return result if len(result) >= 2 else []


def scene_json(sm, now: float) -> dict:
  scene = {"version": 1, "available": False, "path": [], "lanes": [],
           "lead_y": None, "radar_valid": fresh(sm, "radarState", now),
           "vehicle_valid": fresh(sm, "carState", now)}
  if scene["radar_valid"]:
    lead = sm["radarState"].leadOne
    if lead.present and math.isfinite(lead.yRel) and abs(lead.yRel) <= 30:
      scene["lead_y"] = round(lead.yRel, 3)
  if not fresh(sm, "modelV2", now):
    return scene
  md = sm["modelV2"]
  scene["path"] = points(md.position)
  for line, probability in zip(md.laneLines, md.laneLineProbs):
    if math.isfinite(probability) and probability >= 0.35:
      ps = points(line)
      if ps:
        scene["lanes"].append({"points": ps, "probability": round(min(probability, 1.0), 2)})
  scene["available"] = bool(scene["path"])
  return scene
