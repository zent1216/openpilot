import json
import os

import pytest
import requests

from openpilot.junpilot import store
from openpilot.junpilot.issues import GROUP, KEEP_MAX, TITLE, Detector, Frame, IssueLog
from openpilot.junpilot.tests.test_tracker import srv  # noqa: F401

FIX = json.load(open(os.path.join(os.path.dirname(__file__), "fixtures", "issues_1222.json")))["cases"]


def kinds(name):
  d, out = Detector(), []
  for r in FIX[name]:
    out += [(k, v) for k, v in d.update(Frame(*r))]
  return out


@pytest.fixture
def log(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  clock = [1_797_900_000.0]
  return IssueLog(wall=lambda: clock[0]), clock


def test_real_ramp_finds_loose_wheel_and_line():
  got = [k for k, _ in kinds("ramp")]
  assert got.count("steer_loose") >= 3 and "line_cross" in got
  assert max(v["over_cm"] for k, v in kinds("ramp") if k == "line_cross") >= 25


def test_real_truck_suv_shake():
  t = kinds("truck")
  assert [k for k, _ in t] == ["hard_brake"] and t[0][1]["decel"] > 4 and t[0][1]["v0"] > 30
  s = kinds("suv")
  assert [k for k, _ in s] == ["driver_brake"] and s[0][1]["cut_d"] <= 5
  assert "steer_shake" in [k for k, _ in kinds("shake")]


def test_real_normal_minute_is_quiet():
  assert kinds("calm") == []


def seq(frames):
  d, out = Detector(), []
  for i, kw in enumerate(frames):
    out += d.update(Frame(t=100 + i * 0.1, **kw))
  return [k for k, _ in out]


def test_alert_once_and_op_off():
  assert seq([dict(alert="")] * 3 + [dict(alert="직접 운전하세요")] * 10) == ["op_alert"]
  on, off = dict(v=15., engaged=True), dict(v=15., engaged=False)
  assert seq([on] * 5 + [off] * 5) == ["op_off"]
  assert seq([on] * 5 + [dict(v=15., engaged=False, brake=True)] * 5) == []   # 운전자가 끈 것
  assert seq([on] * 5 + [dict(v=15., engaged=False, button=True)] * 5) == []


def test_driver_brake_only_from_longcontrol():
  assert seq([dict(v=10., long=False)] * 5 + [dict(v=10., brake=True)] * 5) == []
  assert seq([dict(v=10., long=True)] * 5 + [dict(v=10., brake=True)] * 5) == ["driver_brake"]


def test_bad_or_skipped_input():
  assert seq([dict(v=float("nan"))] * 5) == []
  d = Detector()
  d.update(Frame(t=1., v=15., engaged=True))
  assert d.update(Frame(t=60., v=15., engaged=False)) == []   # 시간이 건너뛴 사이의 변화는 판단하지 않음


def test_merge_keep_and_reload(log):
  lg, clock = log
  a = lg.add("steer_loose", 8., {"from": 84, "to": 47})
  clock[0] += 3
  assert lg.add("steer_loose", 8., {"from": 95, "to": 77}) is a and a["count"] == 2
  lg.add("mark", 8., {})
  clock[0] += 1
  lg.add("mark", 8., {})                      # 직접 표시는 합치지 않음
  assert len(lg.public()) == 3 and "2번" in lg.public()[-1]["detail"]
  lg.flush(0., force=True)
  again = IssueLog(wall=lambda: clock[0])
  assert [i["id"] for i in again.public()] == [i["id"] for i in lg.public()]
  clock[0] += 7 * 86400 + 60
  assert again.public() == []                 # 7일 지나면 지움
  for _ in range(KEEP_MAX + 20):
    clock[0] += 30
    again.add("mark", 0., {})
  assert len(again.items) == KEEP_MAX


def test_drive_grouping_and_text(log):
  lg, clock = log
  lg.add("mark", 5., {"note": "화물차"})
  clock[0] += 60
  lg.add("hard_brake", 5., {"v0": 34, "v1": 2, "decel": 5.1, "lead_d": 9, "lead_rel": -16})
  clock[0] += 3 * 3600
  lg.add("mark", 0., {})
  d = [i["drive"] for i in lg.public()]
  assert d[0] != d[1] == d[2]
  t = lg.text(version="junpilot-next abc1234").splitlines()
  assert "abc1234" in t[0] and "화물차" in t[1] and "34→2km/h" in t[2] and len(t) == 4


def test_corrupt_file(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  for bad in ([1, 2], {"items": ["x", {"id": 1, "type": "없는종류"}]}):
    store.save("issues.json", bad)
    assert IssueLog().public() == []


def test_titles_cover_all():
  assert set(GROUP) == set(TITLE)


def test_api(srv):  # noqa: F811
  app, url, h = srv
  assert requests.get(url + "/api/issues").status_code == 401
  assert requests.post(url + "/api/issues/mark", json={}).status_code == 401
  item = requests.post(url + "/api/issues/mark", headers=h, json={"note": "커브 " * 60}).json()["item"]
  assert item["type"] == "mark" and len(item["detail"]) < 120
  got = requests.get(url + "/api/issues", headers=h).json()
  assert [i["id"] for i in got["items"]] == [item["id"]] and got["keep_days"] == 7
  assert "내가 표시한 순간" in requests.get(url + "/api/issues/text", headers=h).json()["text"]
  assert store.load("issues.json", {})["items"]          # 바로 저장됨 (전원이 꺼져도 남음)
  for bad in ({}, {"ids": []}, {"ids": ["1"]}, {"ids": [True]}):
    assert requests.post(url + "/api/issues/delete", headers=h, json=bad).status_code == 400
  assert requests.post(url + "/api/issues/delete", headers=h, json={"ids": [item["id"]]}).json()["items"] == []
  hd = {"Authorization": "Bearer " + app.display_token()}
  assert requests.get(url + "/api/issues", headers=hd).status_code == 403   # 보조 화면은 못 봄


def test_collector_wiring(tmp_path, monkeypatch):
  monkeypatch.setenv("JUNPILOT_DIR", str(tmp_path))
  from types import SimpleNamespace as NS
  from openpilot.junpilot import issues
  from openpilot.junpilot.collector import Broadcaster, Collector
  c = Collector(Broadcaster())
  rows = iter([Frame(*r) for r in FIX["suv"]])
  monkeypatch.setattr(issues, "frame_from", lambda sm, t: next(rows))
  for _ in FIX["suv"]:
    c._update_issues(None, NS(onroad=True, t=0.))
  assert [i["type"] for i in c.issues.public()] == ["driver_brake"]
  c._update_issues(None, NS(onroad=False, t=1.))
  assert store.load("issues.json", {})["items"] and c.issue_frame is None   # 시동 끄면 바로 저장
