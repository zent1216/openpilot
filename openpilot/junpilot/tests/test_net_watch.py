import threading

from openpilot.junpilot import net_watch, store


def test_parse_link():
  t = "Connected to aa:bb\n\tSSID: PV5\n\tfreq: 2437\n\tsignal: -61 dBm\n"
  assert net_watch.parse_link(t) == {"ssid": "PV5", "freq": 2437, "signal": -61}
  assert net_watch.parse_link("Not connected.") == {}


def test_logs_only_changes_and_drop_summary(tmp_path, monkeypatch):
  monkeypatch.setattr(store, "data_dir", lambda: str(tmp_path))
  monkeypatch.setattr(net_watch, "_wifi_iface", lambda: "wlan0")
  monkeypatch.setattr(net_watch.time, "sleep", lambda s: None)
  stop = threading.Event()
  seq = [
    {"oper": "up", "ssid": "PV5", "ip": "10.0.0.2", "freq": 2437, "signal": -55},
    {"oper": "up", "ssid": "PV5", "ip": "10.0.0.2", "freq": 2437, "signal": -58},
    {"oper": "down", "ip": ""},
    {"oper": "up", "ssid": "PV5", "ip": "10.0.0.2", "freq": 2437, "signal": -70},
  ]
  i = [0]
  clock = [1000.0]

  def read(iface, ping):
    if i[0] >= len(seq):
      stop.set()
      return seq[-1]
    r = dict(seq[i[0]])
    i[0] += 1
    return r

  def now():
    clock[0] += 2
    return clock[0]

  net_watch.watch(stop, read, now)
  ent = net_watch.recent()
  changes = [e for e in ent if e["ev"] == "change"]
  assert len(changes) == 3  # 연결 → 끊김 → 연결 (신호만 바뀐 건 기록 안 함)
  assert changes[1]["prev_signal"] == -58
  s = net_watch.summarize(ent)
  assert s["drops"] == 1 and s["last_drop_signal"] == -58
