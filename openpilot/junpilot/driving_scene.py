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


def side_tracks(sm, now: float, lead_y, lead_d=None) -> list[list[float]]:
  """앞 레이더 트랙 중 옆 차로(1.6~7m) 차와, 같은 차로에서 선행차보다 더 앞에 있는 차를
  [앞 거리, 왼쪽+, 상대속도] 로 골라 보낸다. 최대 6대. 표시 전용."""
  if not fresh(sm, "radarTracks", now):
    return []
  try:
    v_ego = float(sm["carState"].vEgo) if fresh(sm, "carState", now) else 0.0
    pts = list(sm["radarTracks"].points)
  except (AttributeError, KeyError, TypeError):
    return []
  result = []
  for p in pts:
    d, y, vr = float(p.dRel), float(p.yRel), float(p.vRel)
    if not (math.isfinite(d) and math.isfinite(y) and math.isfinite(vr)):
      continue
    if not (0.5 <= d <= 80.0 and abs(y) <= 7.0):
      continue
    if abs(y) < 1.6 and (lead_d is None or d < lead_d + 4.0):  # 같은 차로는 선행차 너머만
      continue
    if v_ego > 3.0 and v_ego + vr < 2.0:  # 서 있는 물체(가드레일·표지판)는 빼기
      continue
    if lead_y is not None and lead_d is not None and abs(y - lead_y) < 1.5 and abs(d - lead_d) < 4.0:
      continue  # 선행차 자신
    result.append([round(d, 1), round(y, 2), round(vr, 1)])
  result.sort(key=lambda t: t[0])
  return result[:6]


def scene_json(sm, now: float) -> dict:
  scene = {"version": 1, "available": False, "path": [], "lanes": [],
           "lead_y": None, "radar_valid": fresh(sm, "radarState", now),
           "vehicle_valid": fresh(sm, "carState", now)}
  lead_d = None
  if scene["radar_valid"]:
    lead = sm["radarState"].leadOne
    if lead.present and math.isfinite(lead.yRel) and abs(lead.yRel) <= 30:
      scene["lead_y"] = round(lead.yRel, 3)
      d = getattr(lead, "dRel", None)
      lead_d = float(d) if d is not None and math.isfinite(d) else None
  scene["tracks"] = side_tracks(sm, now, scene["lead_y"], lead_d)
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
