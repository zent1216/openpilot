from openpilot.junpilot.device import OFFICIAL_SETTINGS
from openpilot.junpilot.setting_sections import CATEGORY_NAMES, categories_payload, section_of
from openpilot.junpilot.store import JUNPILOT_SETTINGS


def test_every_setting_has_a_known_section():
  for k in list(OFFICIAL_SETTINGS) + list(JUNPILOT_SETTINGS):
    assert section_of(k) in CATEGORY_NAMES, k
  for k, spec in JUNPILOT_SETTINGS.items():
    assert spec["section"] == section_of(k)


def test_no_empty_category():
  used = {section_of(k) for k in list(OFFICIAL_SETTINGS) + list(JUNPILOT_SETTINGS)}
  assert used == set(CATEGORY_NAMES)


def test_payload_shape():
  p = categories_payload()
  assert [c["name"] for c in p] == CATEGORY_NAMES
  assert all(c["title"] and c["sub"] for c in p)
  assert next(c for c in p if c["name"] == "보정")["desc"]


def test_calibration_group_contents():
  cal = {k for k in JUNPILOT_SETTINGS if section_of(k) == "보정"}
  assert cal == {"curve_steer", "steer_timing", "speed_cal", "lane_center", "lane_offset", "steer_stock", "cam_height_fix"}


def test_main_group_has_only_simple_options():
  main = {k for k in JUNPILOT_SETTINGS if section_of(k) == "주행"}
  assert main == {"cruise_style", "long_gap", "long_gap_start", "auto_slow", "center_learn", "style_learn", "op1_first", "inner_guard"}
  p = categories_payload()
  assert p[0]["name"] == "주행" and not p[0]["advanced"]
  assert all(c["advanced"] for c in p if c["name"] in ("크루즈", "롱컨", "조향", "내비", "감시", "학습", "보정"))


def test_stock_cruise_tab_locks_with_longcon():
  from openpilot.junpilot.setting_sections import categories_payload, section_of
  assert section_of("follow_gap") == section_of("auto_gap") == "크루즈"
  assert section_of("cruise_learn") == "학습"
  assert section_of("cruise_auto") == "롱컨"
  off = {c["name"]: c for c in categories_payload(False)}
  on = {c["name"]: c for c in categories_payload(True)}
  assert not off["크루즈"].get("locked") and on["크루즈"]["locked"]
  assert not on["롱컨"].get("locked")
