"""조각을 받던 휴대폰 연결이 갑자기 멈추면, 다시 붙은 연결이 곧 이어받는지."""
import json
import os
import socket
import threading
import time
from urllib.parse import urlparse

import pytest

from openpilot.junpilot.tests.test_ai_transfer import ROUTE, recording
from openpilot.junpilot.tests.test_server import env, paired  # noqa: F401
from openpilot.junpilot.web import server


@pytest.mark.parametrize("driving", [True, False])
def test_stalled_phone_frees_the_slot(env, monkeypatch, driving):
  app, dev, base = env
  monkeypatch.setattr(server, "PIECE_STALL", 0.5)
  client = paired(app, base)
  api = base + "/api/ai-log"
  assert client.post(api, json={"mode": "phone", "protocol": 2}).ok
  recording(dev)
  data = os.urandom(12_000_000)
  (dev.root / f"{ROUTE}--0" / "fcamera.hevc").write_bytes(data)
  app.transfer.archive.mark("mark")
  if not driving:
    monkeypatch.setattr(dev, "is_onroad", lambda: False)
  app.transfer.healthy = lambda: True
  # 영상 조각이 나올 때까지 앞 조각을 받는다
  for _ in range(20):
    r = client.post(api + "/next", json={"protocol": 2})
    key = r.headers["X-Junpilot-Piece"]
    if "fcamera.hevc.jp" in key:
      break
    assert client.post(api + "/ack", json={"protocol": 2, "key": key}).ok
  assert "fcamera.hevc.jp" in key

  u = urlparse(base)
  s = socket.socket()
  s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
  s.connect((u.hostname, u.port))
  body = json.dumps({"protocol": 2}).encode()
  cookie = "; ".join(f"{k}={v}" for k, v in client.cookies.get_dict().items())
  s.sendall((f"POST /api/ai-log/next HTTP/1.1\r\nHost: x\r\nCookie: {cookie}\r\nContent-Type: application/json\r\n"
             f"Content-Length: {len(body)}\r\n\r\n").encode() + body)   # 받기만 하고 읽지 않음 = 끊긴 휴대폰
  time.sleep(0.2)
  assert client.post(api + "/next", json={"protocol": 2}).status_code == 409   # 정상 전송 중에는 겹치지 않게
  end = time.monotonic() + 8
  while (r := client.post(api + "/next", json={"protocol": 2})).status_code == 409 and time.monotonic() < end:
    time.sleep(0.1)
  s.close()
  assert r.ok and r.headers["X-Junpilot-Piece"] == key   # 같은 조각을 처음부터 다시
  assert r.content == data[:len(r.content)] and len(r.content) == 4 * 1024**2


@pytest.mark.parametrize("video", [True, False])
def test_slow_but_moving_link_is_not_cut(monkeypatch, video):
  # Even a single 64 KiB write takes longer than the idle timeout.
  monkeypatch.setattr(server, "PIECE_STALL", 0.6)
  data = os.urandom(2 * 65536 + 7)
  a, b = socket.socketpair()
  with a, b:
    a.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
    b.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
    got = bytearray()

    def receive():
      while chunk := b.recv(1024):
        got.extend(chunk)
        time.sleep(0.02)

    reader = threading.Thread(target=receive, daemon=True)
    reader.start()
    ok = server.send_piece(a, data, (lambda: 524288) if video else None)
    a.shutdown(socket.SHUT_WR)
    reader.join(6)
    assert ok and got == data and a.gettimeout() is None


@pytest.mark.parametrize("stop", ["timeout", "closed", "paused"])
def test_partial_send_stops_and_restores_timeout(stop, monkeypatch):
  monkeypatch.setattr(server, "PIECE_STALL", 0.05)
  class Link:
    timeout = 23
    sent = 0

    def gettimeout(self):
      return self.timeout

    def settimeout(self, value):
      self.timeout = value

    def fileno(self):
      return -1   # 진짜 소켓이 아님: 리눅스에서 송신 대기량 조회가 실패하는 경우와 같음

    def send(self, view):
      assert self.timeout == server.PIECE_STALL
      if self.sent:
        assert stop != "paused"
        if stop == "timeout":
          time.sleep(self.timeout)
          raise socket.timeout()
        return 0
      self.sent = 37
      return self.sent

  link = Link()
  def rate():
    return 0 if stop == "paused" and link.sent else 2097152
  assert not server.send_piece(link, b"x" * 100, rate)
  assert link.sent == 37 and link.timeout == 23


def test_queue_draining_while_socket_not_writable(monkeypatch):
  # No new send succeeds for 15 seconds. The queue shrinks through second 15,
  # then stalls. Only those final 10 seconds count towards disconnection.
  class Link:
    now = 0
    timeout = None

    def gettimeout(self):
      return self.timeout

    def settimeout(self, value):
      self.timeout = value

    def send(self, view):
      self.now += self.timeout
      assert self.now <= 26
      raise TimeoutError

  link = Link()
  from types import SimpleNamespace
  monkeypatch.setattr(server, "time", SimpleNamespace(monotonic=lambda: link.now))
  monkeypatch.setattr(server, "_pending_bytes", lambda s: 100 - min(15, int(s.now)))
  assert not server.send_piece(link, b"x")
  assert link.now == 25 and link.timeout is None
