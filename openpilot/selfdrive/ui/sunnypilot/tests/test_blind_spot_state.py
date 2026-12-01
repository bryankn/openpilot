from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.sunnypilot.onroad.blind_spot_state import blindspot_warning


def _cs(lb=False, rb=False):
  return SimpleNamespace(leftBlindspot=lb, rightBlindspot=rb)


def _cs_sp(lu=False, ru=False):
  return SimpleNamespace(leftBlindspotUnavailable=lu, rightBlindspotUnavailable=ru)


@pytest.mark.parametrize("occupied,unavailable,expected", [
  (False, False, False),  # clear
  (True, False, True),    # real warning
  (True, True, False),    # SNA: not shown as a detected vehicle
  (False, True, False),
])
def test_blindspot_warning(occupied, unavailable, expected):
  assert blindspot_warning(_cs(lb=occupied), _cs_sp(lu=unavailable), left=True) == expected
  assert blindspot_warning(_cs(rb=occupied), _cs_sp(ru=unavailable), left=False) == expected


def test_sides_independent():
  cs, cs_sp = _cs(lb=True, rb=True), _cs_sp(lu=True, ru=False)
  assert not blindspot_warning(cs, cs_sp, left=True)
  assert blindspot_warning(cs, cs_sp, left=False)


def test_default_carstatesp_keeps_old_behaviour():
  # carStateSP never received / other brands: fields default False -> same as before the change
  from openpilot.cereal import custom
  cs_sp = custom.CarStateSP.new_message()
  assert blindspot_warning(_cs(lb=True), cs_sp, left=True)
