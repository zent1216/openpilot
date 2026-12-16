import requests

from openpilot.junpilot import drive, gdrive


class R:
  def __init__(self, status=200, body=None, text="", headers=None):
    self.status_code, self._b, self.text, self.headers = status, body or {}, text, headers or {}

  def json(self):
    return self._b

  def raise_for_status(self):
    if self.status_code >= 400:
      raise requests.HTTPError(str(self.status_code))


class FakeHttp:
  def __init__(self, script):
    self.script, self.calls = list(script), []

  def request(self, method, url, **kw):
    self.calls.append((method, url, kw))
    r = self.script.pop(0)
    if isinstance(r, Exception):
      raise r
    return r


def _setup(monkeypatch, script):
  fake = FakeHttp(script)
  monkeypatch.setattr(gdrive, "_http", lambda: fake)
  monkeypatch.setattr(gdrive, "_auth", lambda: {"Authorization": "Bearer t"})
  monkeypatch.setattr(gdrive.time, "sleep", lambda s: None)
  return fake


def test_small_file_is_one_request(monkeypatch):
  fake = _setup(monkeypatch, [R(200, {"id": "a"})])
  seen = []
  res = gdrive.upload("1_qlog.zst", "folder", 5, [b"hello"], seen.append)
  assert res == {"id": "a"} and seen == [5] and len(fake.calls) == 1
  m, url, kw = fake.calls[0]
  assert m == "POST" and "uploadType=multipart" in url
  assert b'"name": "1_qlog.zst"' in kw["data"] and b'"folder"' in kw["data"] and b"hello" in kw["data"]
  assert kw["headers"]["Content-Type"].startswith("multipart/related; boundary=")


def test_big_file_resumable_in_chunks(monkeypatch):
  fake = _setup(monkeypatch, [R(200, headers={"Location": "https://up/s1"}), R(308), R(201, {"id": "z"})])
  size = gdrive.MULTIPART_MAX + 100
  got = []
  res = gdrive.upload("big", "f", size, [b"a" * (size - 10), b"b" * 10], got.append)
  assert res == {"id": "z"} and got == [size - 10, 10]
  assert [c[0] for c in fake.calls] == ["POST", "PUT", "PUT"]
  assert fake.calls[1][2]["headers"]["Content-Range"] == f"bytes 0-{size - 11}/{size}"
  assert fake.calls[2][2]["headers"]["Content-Range"] == f"bytes {size - 10}-{size - 1}/{size}"


def test_retries_rate_limit_then_succeeds(monkeypatch):
  fake = _setup(monkeypatch, [R(429), R(403, text='{"reason":"userRateLimitExceeded"}'), R(503), R(200, {"id": "ok"})])
  assert gdrive.upload("x", "f", 3, [b"abc"]) == {"id": "ok"}
  assert len(fake.calls) == 4


def test_does_not_retry_real_errors(monkeypatch):
  fake = _setup(monkeypatch, [R(404), R(200)])
  try:
    gdrive.upload("x", "f", 3, [b"abc"])
    raise AssertionError("should fail")
  except requests.HTTPError:
    pass
  assert len(fake.calls) == 1


def test_retries_connection_error_and_gives_up(monkeypatch):
  fake = _setup(monkeypatch, [requests.ConnectionError(), R(200, {"id": "ok"})])
  assert gdrive.upload("x", "f", 3, [b"abc"]) == {"id": "ok"}
  assert len(fake.calls) == 2
  fake = _setup(monkeypatch, [requests.ConnectionError()] * 5)
  try:
    gdrive.upload("x", "f", 3, [b"abc"])
    raise AssertionError("should fail")
  except requests.ConnectionError:
    pass
  assert len(fake.calls) == 5


def test_empty_file(monkeypatch):
  fake = _setup(monkeypatch, [R(200, headers={"Location": "https://up/s"}), R(200, {"id": "e"})])
  assert gdrive.upload("e", "f", 0, []) == {"id": "e"}
  assert [c[0] for c in fake.calls] == ["POST", "PUT"]


def test_job_starts_big_pieces_first_and_reports_stats(tmp_path, monkeypatch):
  order = []
  monkeypatch.setattr(gdrive, "folder", lambda name, parent=None: {"id": "f", "webViewLink": "L"})

  def up(name, parent, size, chunks, on_bytes=lambda n: None):
    b"".join(chunks)
    order.append((name, size))
    on_bytes(size)
    return {}
  monkeypatch.setattr(gdrive, "upload", up)
  monkeypatch.setattr(gdrive, "connected", lambda: True)
  files = []
  for name, n in (("s.zst", 100), ("m.zst", 6 * 1024 * 1024), ("t.zst", 200)):
    p = tmp_path / name
    p.write_bytes(b"x" * n)
    files.append((name, str(p)))
  monkeypatch.setattr(drive, "PARALLEL", 1)  # 한 줄로 돌려 시작 순서를 그대로 본다
  job = drive.UploadJob("b", files, {"route": "r"})
  job.run()
  names = [n for n, _ in order]
  assert names[0] == "meta.json" and names[1] == "m.zst"
  st = job.status()
  assert st["state"] == "완료" and st["stats"]["files"] == 3 and st["stats"]["big_files"] == 1 and st["stats"]["small_files"] == 2
