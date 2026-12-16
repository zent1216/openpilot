from openpilot.junpilot.device import Device


class FakeParams:
  def __init__(self, d):
    self.d = dict(d)

  def get(self, k, return_default=False):
    return self.d.get(k)

  def get_bool(self, k):
    return bool(self.d.get(k))

  def put_bool(self, k, v):
    self.d[k] = v

  def remove(self, k):
    self.d.pop(k, None)


def make(d):
  dev = Device.__new__(Device)
  dev.params = FakeParams(d)
  return dev


def test_stale_update_cleared_when_same_version():
  dev = make({"UpdateAvailable": True, "UpdaterCurrentDescription": "0.11.4 / junpilot / b5e0fe2 / Nov 30",
              "UpdaterNewDescription": "0.11.4 / junpilot / b5e0fe2 / Nov 30"})
  out = dev.info()
  assert out["UpdateAvailable"] is False
  assert out["UpdaterNewDescription"] is None
  assert dev.params.d["UpdateAvailable"] is False
  assert "UpdaterNewDescription" not in dev.params.d


def test_real_new_update_kept():
  dev = make({"UpdateAvailable": True, "UpdaterCurrentDescription": "0.11.4 / junpilot / aaa / Nov 29",
              "UpdaterNewDescription": "0.11.4 / junpilot / bbb / Nov 30"})
  out = dev.info()
  assert out["UpdateAvailable"] is True
  assert out["UpdaterNewDescription"].endswith("Nov 30")
