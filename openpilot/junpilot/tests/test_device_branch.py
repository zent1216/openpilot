import pytest

from openpilot.junpilot import device


class P(dict):
  def get(self, k, *a, **kw): return super().get(k)
  def put(self, k, v): self[k] = v


def _dev(**params):
  d = device.Device.__new__(device.Device)
  d.params = P(params)
  d.calls = []
  d.check_update = lambda download=False: d.calls.append(download) or True
  return d


def test_set_branch_allowlist_and_starts_download():
  d = _dev(GitBranch=b"junpilot")
  for bad in ("master", "release3", "junpilot ", "", "junpilot-next2"):
    with pytest.raises(ValueError):
      d.set_branch(bad)
  assert "UpdaterTargetBranch" not in d.params and d.calls == []
  assert d.set_branch("junpilot-next") is True
  assert d.params["UpdaterTargetBranch"] == "junpilot-next" and d.calls == [True]
  st = d.branch_state()
  assert st["current"] == "junpilot" and st["target"] == "junpilot-next"


def test_branch_state_defaults_to_current():
  st = _dev(GitBranch=b"junpilot-next").branch_state()
  assert st["current"] == st["target"] == "junpilot-next"
  assert [c["id"] for c in st["choices"]] == ["junpilot", "junpilot-next", "junpilot-next-codex"]


def test_codex_round_trip():
  from openpilot.junpilot import recovery
  assert device.BRANCHES == recovery.BRANCHES
  for current, target in (("junpilot-next", "junpilot-next-codex"), ("junpilot-next-codex", "junpilot-next"), ("junpilot-next-codex", "junpilot")):
    d = _dev(GitBranch=current.encode())
    assert d.set_branch(target)
    assert d.branch_state()["target"] == target and d.calls == [True]
    with pytest.raises(ValueError):
      d.set_branch("junpilot-next-codex-other")
    assert d.calls == [True]
