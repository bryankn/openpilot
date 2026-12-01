import json
import re
from pathlib import Path

import pytest

from openpilot.sunnypilot.selfdrive.ui.alert_volume import MIN_ALERT_VOLUME_FLOORS, apply_volume_floor, min_alert_volume_floor

OPENPILOT_DIR = Path(__file__).resolve().parents[4]


def test_automatic_is_stock():
  assert min_alert_volume_floor(0) == 0.0
  for v in (0.0, 0.067, 0.5, 1.0):
    assert apply_volume_floor(v, min_alert_volume_floor(0)) == v


@pytest.mark.parametrize("bad", [None, "x", -1, 4, 99])
def test_invalid_values_fall_back_to_automatic(bad):
  assert min_alert_volume_floor(bad) == 0.0


def test_floors_increase_and_stay_in_range():
  floors = [MIN_ALERT_VOLUME_FLOORS[k] for k in sorted(MIN_ALERT_VOLUME_FLOORS)]
  assert floors == sorted(floors)
  assert all(0.0 <= f <= 1.0 for f in floors)
  assert floors[-1] == 1.0


@pytest.mark.parametrize("level", sorted(MIN_ALERT_VOLUME_FLOORS))
@pytest.mark.parametrize("volume", [0.0, 0.067, 0.3, 1.0])
def test_floor_never_lowers_volume(level, volume):
  out = apply_volume_floor(volume, min_alert_volume_floor(level))
  assert out >= volume
  assert out >= min_alert_volume_floor(level)


def test_param_is_declared():
  src = (OPENPILOT_DIR / "common" / "params_keys.h").read_text(encoding="utf-8")
  assert re.search(r'\{"MinAlertVolume", \{PERSISTENT \| BACKUP, INT, "0"\}\}', src)


def test_sunnylink_option_values_match_floors():
  settings = json.loads((OPENPILOT_DIR / "sunnypilot" / "sunnylink" / "settings_ui.json").read_text(encoding="utf-8"))

  def find(node):
    if isinstance(node, dict):
      if node.get("key") == "MinAlertVolume":
        return node
      node = list(node.values())
    if isinstance(node, list):
      for n in node:
        if (r := find(n)) is not None:
          return r
    return None

  item = find(settings)
  assert item is not None
  assert sorted(o["value"] for o in item["options"]) == sorted(MIN_ALERT_VOLUME_FLOORS)
