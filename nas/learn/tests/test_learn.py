import json

import numpy as np

from learn import approval
from learn.analyze import analyze, load

FIELDS = ["t", "v", "a", "steer_deg", "curv", "curv_model", "a_model", "k_ahead", "drv_tq", "brake", "gas",
          "blinker", "lat", "long", "cruise", "set_kph", "lead", "d_rel", "v_rel", "lane_l", "lane_r", "steer_pressed", "gap",
          "lat_deg", "lon_deg", "bearing"]


def make(path, gain=0.9, lag=3, thw=1.4, lane_bias=-0.08, minutes=12, seed=1):
  """내가 모델보다 gain 배로, lag 샘플(0.1초 단위) 늦게 돌리고, thw초 간격으로 따라가고, 차선 가운데보다 lane_bias m 쪽에 붙는 운전."""
  rng = np.random.default_rng(seed)
  n = minutes * 600
  t = np.arange(n) * 0.1
  model = 0.012 * np.sin(t / 7.0) + 0.004 * np.sin(t / 2.3)
  model[(np.arange(n) // 1500) % 2 == 1] = 0.0  # 직선 구간
  actual = gain * np.roll(model, lag) + rng.normal(0, 0.0002, n)
  v = 22.0 + 4 * np.sin(t / 40.0)
  rows = []
  for i in range(n):
    lead = 1 if (i // 3000) % 2 == 0 else 0
    lane_c = lane_bias
    rows.append([1.7e9 + t[i], v[i], -0.4 if (i % 200) < 20 else 0.0, 0, actual[i], model[i], 0, 0, 0, 0, 0,
                 0, 0, 0, 0, 0, lead, thw * v[i] if lead else 0, 0.1 if lead else 0,
                 -1.8 + lane_c, 1.8 + lane_c, 0, 0, 37.5, 127.0, 90])
  with open(path, "w") as f:
    f.write(json.dumps({"v": 1, "fields": FIELDS, "period": 0.1}) + "\n")
    for r in rows:
      f.write(json.dumps([round(x, 5) if isinstance(x, float) else x for x in r]) + "\n")


def test_recovers_driver_habits(tmp_path):
  p = tmp_path / "shadow.jsonl"
  make(p)
  prof = analyze([load(str(p))])
  s = prof["steer"]["60-90"]
  assert 0.85 <= s["gain"] <= 0.95
  assert s["lag"] == 0.15  # 실제 0.3초 늦게 돌렸지만 한계(0.15초)로 잘림
  assert abs(prof["gap"]["60-90"]["value"] - 1.4) < 0.05
  assert abs(prof["lane_offset"]["value"] - 8.0) < 1.0  # 차선 가운데가 차보다 왼쪽 8cm → 내 차는 오른쪽에 붙어 달림 → 선호 위치 +8cm
  assert prof["manual_rows"] == prof["rows"]


def test_cruise_rows_ignored(tmp_path):
  p = tmp_path / "s.jsonl"
  make(p)
  d = load(str(p)); d["cruise"][:] = 1
  prof = analyze([d])
  assert prof["manual_rows"] == 0 and not prof["steer"] and not prof["gap"]


def test_approval_flow(tmp_path, monkeypatch):
  monkeypatch.setattr(approval, "STATE", str(tmp_path / "learn"))
  a, b, c = (tmp_path / f"{x}.jsonl" for x in "abc")
  make(a); make(b, gain=0.92, thw=1.45, seed=2); make(c, gain=1.1, thw=1.9, seed=3)
  pa, pb, pc = (analyze([load(str(x))]) for x in (a, b, c))
  r1 = approval.submit(pa)
  assert r1["status"] == "pending" and approval.approved() is None        # 처음엔 사람이 승인
  approval.approve(r1["id"])
  assert approval.approved()["approved_by"] == "user"
  r2 = approval.submit(pb)
  assert r2["status"] == "auto_approved"                                   # 기준 안이면 자동 승인
  r3 = approval.submit(pc)
  assert r3["status"] == "pending" and r3["diff"]["over"]                  # 기준을 넘으면 대기
  approval.reject(r3["id"])
  assert not approval.pending()
  assert approval.rollback()["id"] == r1["id"]                             # 이전 승인본으로 되돌리기
  exp = json.load(open(tmp_path / "learn" / "profile.json"))
  assert exp["version"] == 1 and all(isinstance(v, float) for v in exp["values"].values())


def test_new_item_needs_approval(tmp_path, monkeypatch):
  monkeypatch.setattr(approval, "STATE", str(tmp_path / "learn"))
  p = tmp_path / "a.jsonl"; make(p)
  prof = analyze([load(str(p))])
  approval.approve(approval.submit(prof)["id"])
  more = json.loads(json.dumps(prof)); more["decel"] = {"value": 0.9, "n": 500}
  assert approval.submit(more)["status"] == "pending"                      # 기준에 없던 새 항목
