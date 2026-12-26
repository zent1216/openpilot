"""조각을 받던 휴대폰 연결이 갑자기 멈추면, 다시 붙은 연결이 곧 이어받는지."""
import json
import os
import socket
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


def test_slow_but_moving_link_is_not_cut(monkeypatch):
  monkeypatch.setattr(server, "PIECE_STALL", 0.3)
  a, b = socket.socketpair()
  got = bytearray()

  def write(chunk):
    a.sendall(chunk)
    time.sleep(0.1)          # 전체는 제한 시간을 넘지만 덩어리는 계속 나감
    while len(got) < total[0] + len(chunk):
      got.extend(b.recv(65536))
    total[0] = len(got)
  total = [0]
  data = os.urandom(6 * 65536 + 7)
  assert server.send_piece(a, write, data) and got == data and a.gettimeout() is None
  a.close()
  b.close()
