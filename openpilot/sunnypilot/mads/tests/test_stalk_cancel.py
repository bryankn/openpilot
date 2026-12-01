import pytest

from openpilot.sunnypilot.mads.stalk_cancel import LONG_OFF_GUARD_S, cancel_press_disables_lateral as f

OK = {"setting_on": True, "pressed": True, "mads_enabled": True, "selfdrive_enabled": False, "long_off_time_s": 5.0,
      "brake_pressed": False}


def test_second_cancel_disables_lateral():
  assert f(**OK)


@pytest.mark.parametrize("change", [
  {"setting_on": False},
  {"pressed": False},               # release event of the same stalk push
  {"mads_enabled": False},
  {"selfdrive_enabled": True},      # first cancel: longitudinal still engaged
  {"long_off_time_s": 0.0},         # cruise state dropped just before the cancel arrived (seen on Tesla)
  {"long_off_time_s": LONG_OFF_GUARD_S - 0.01},
  {"brake_pressed": True},          # Tesla reports a cancel when braking too
])
def test_not_disabled(change):
  assert not f(**{**OK, **change})


def test_guard_boundary():
  assert f(**{**OK, "long_off_time_s": LONG_OFF_GUARD_S})
