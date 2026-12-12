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
  assert cal == {"curve_steer", "steer_timing", "speed_cal", "lane_center", "lane_offset"}
