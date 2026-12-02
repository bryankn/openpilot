"""Tests for the optional features ported from StarPilot: min lane width, one change per signal,
Highway Smoothing and Lead Approach Buffer. Every feature must be a no-op when its setting is off."""
import math
import sys
import types
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.controls.lib.adjacent_lane import adjacent_lane_available, read_min_width
from openpilot.sunnypilot.selfdrive.controls.lib.highway_smoothing import HighwaySmoothing, level_to_gain
from openpilot.sunnypilot.selfdrive.controls.lib.lead_approach import MAX_FOLLOW, LeadApproachBuffer

XS = list(np.linspace(0, 100, ModelConstants.IDX_N))


def _line(y):
  return SimpleNamespace(x=XS, y=[y] * len(XS))


def _model(lane=3.5, left_edge=None, right_edge=None):
  # laneLines: far-left, left, right, far-right; ego lane 3.5 m wide centered at 0 (y positive = right)
  return SimpleNamespace(
    laneLines=[_line(-1.75 - lane), _line(-1.75), _line(1.75), _line(1.75 + lane)],
    roadEdges=[_line(left_edge if left_edge is not None else -1.75 - lane - 1.0),
               _line(right_edge if right_edge is not None else 1.75 + lane + 1.0)],
    laneLineProbs=[0.9] * 4, laneLineStds=[0.1] * 4, roadEdgeStds=[0.2] * 2)


# ---------- adjacent lane width ----------

def test_read_min_width():
  assert read_min_width(0) == 0.0 and read_min_width(2) == 2.75 and read_min_width(9) == 0.0 and read_min_width(None) == 0.0


@pytest.mark.parametrize("direction", [-1, 1])
def test_wide_lane_available(direction):
  assert adjacent_lane_available(_model(lane=3.5), direction, 3.0)


@pytest.mark.parametrize("direction", [-1, 1])
def test_narrow_lane_blocked(direction):
  assert not adjacent_lane_available(_model(lane=2.4), direction, 2.5)


def test_road_edge_closer_than_lane_blocks():
  assert not adjacent_lane_available(_model(lane=3.5, left_edge=-2.5), -1, 2.5)
  assert adjacent_lane_available(_model(lane=3.5, left_edge=-2.5), 1, 2.5)  # other side unaffected


def test_invalid_model_blocks():
  m = _model()
  m.laneLineProbs = [float("nan")] * 4
  assert not adjacent_lane_available(m, 1, 2.5)
  assert not adjacent_lane_available(SimpleNamespace(), 1, 2.5)


# ---------- DesireHelper integration (Params stubbed) ----------

PARAMS: dict = {}


class _FakeParams:
  def get(self, key, return_default=False):
    return PARAMS.get(key, 0)

  def get_bool(self, key):
    return bool(PARAMS.get(key, False))


@pytest.fixture
def DH(monkeypatch):
  stub = types.ModuleType("openpilot.common.params")
  stub.Params = _FakeParams
  monkeypatch.setitem(sys.modules, "openpilot.common.params", stub)
  for mod in [m for m in sys.modules if m.endswith(("desire_helper", "auto_lane_change", "lane_turn_desire"))]:
    monkeypatch.delitem(sys.modules, mod)
  from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
  return DesireHelper


def _cs(left=True, torque=0.0):
  return SimpleNamespace(vEgo=25.0, leftBlinker=left, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
                         steeringPressed=torque != 0.0, steeringTorque=torque, brakePressed=False)


def _drive(DH, settings, model, torque=0.0, steps=40, dh=None):
  from openpilot.cereal import log
  PARAMS.clear()
  PARAMS.update({"AutoLaneChangeTimer": 2, **settings})  # 0.5 s nudgeless
  dh = dh or DH()
  dh.update(_cs(left=False), True, 0.0, model=model)
  states = []
  for _ in range(steps):
    dh.update(_cs(torque=torque), True, 0.0, model=model)
    states.append(dh.lane_change_state)
  return log.LaneChangeState.laneChangeStarting in states, dh


def test_min_width_off_is_unchanged(DH):
  started, _ = _drive(DH, {"LaneChangeMinWidth": 0}, model=None)  # no model at all, option off -> as before
  assert started


def test_min_width_blocks_auto_into_narrow_lane(DH):
  started, _ = _drive(DH, {"LaneChangeMinWidth": 1}, model=_model(lane=2.0))
  assert not started


def test_min_width_allows_auto_into_wide_lane(DH):
  started, _ = _drive(DH, {"LaneChangeMinWidth": 3}, model=_model(lane=3.5))
  assert started


def test_min_width_nudge_still_works(DH):
  started, _ = _drive(DH, {"LaneChangeMinWidth": 4}, model=_model(lane=2.0), torque=1.0)
  assert started


def _complete_lane_change_then_continue(DH, settings):
  from openpilot.cereal import log
  PARAMS.clear()
  PARAMS.update({"AutoLaneChangeTimer": 0, **settings})  # nudge mode, so each change needs a nudge
  dh = DH()
  dh.update(_cs(left=False), True, 0.0)
  for _ in range(3):
    dh.update(_cs(torque=1.0), True, 0.0)  # first lane change starts
  assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting
  for _ in range(20):
    dh.update(_cs(), True, 0.0)  # lane_change_prob 0 -> back to preLaneChange, blinker still on
  started_again = False
  for _ in range(20):
    dh.update(_cs(torque=1.0), True, 0.0)
    started_again |= dh.lane_change_state == log.LaneChangeState.laneChangeStarting
  return started_again


def test_once_per_signal_off_allows_second_change(DH):
  assert _complete_lane_change_then_continue(DH, {"LaneChangeOncePerSignal": False})


def test_once_per_signal_on_blocks_second_change(DH):
  assert not _complete_lane_change_then_continue(DH, {"LaneChangeOncePerSignal": True})


# ---------- lane change hints (display only) ----------

def _hints(DH, settings, model, torque=0.0, steps=40):
  PARAMS.clear()
  PARAMS.update({"AutoLaneChangeTimer": 2, **settings})
  dh = DH()
  dh.update(_cs(left=False), True, 0.0, model=model)
  hints = []
  for _ in range(steps):
    dh.update(_cs(torque=torque), True, 0.0, model=model)
    hints.append(dh.lane_change_hint)
  return hints


def test_hint_none_when_options_off(DH):
  assert set(_hints(DH, {}, model=_model(lane=2.0))) == {0}


def test_hint_narrow_lane_after_auto_timer(DH):
  from openpilot.selfdrive.controls.lib.desire_helper import LaneChangeHint
  hints = _hints(DH, {"LaneChangeMinWidth": 3}, model=_model(lane=2.0))
  assert hints[0] == LaneChangeHint.NONE  # normal prompt until auto lane change would have started
  assert hints[-1] == LaneChangeHint.NARROW_LANE


def test_hint_not_shown_for_wide_lane(DH):
  assert set(_hints(DH, {"LaneChangeMinWidth": 3}, model=_model(lane=3.5))) == {0}


def test_hint_not_shown_in_nudge_mode(DH):
  # nudge mode never changes lanes on its own, so the normal "Steer Left" prompt already fits
  assert set(_hints(DH, {"AutoLaneChangeTimer": 0, "LaneChangeMinWidth": 3}, model=_model(lane=2.0))) == {0}


def test_hint_once_per_signal(DH):
  from openpilot.cereal import log
  from openpilot.selfdrive.controls.lib.desire_helper import LaneChangeHint
  PARAMS.clear()
  PARAMS.update({"AutoLaneChangeTimer": 0, "LaneChangeOncePerSignal": True})
  dh = DH()
  dh.update(_cs(left=False), True, 0.0)
  for _ in range(3):
    dh.update(_cs(torque=1.0), True, 0.0)
  assert dh.lane_change_state == log.LaneChangeState.laneChangeStarting
  for _ in range(20):
    dh.update(_cs(), True, 0.0)
  assert dh.lane_change_state == log.LaneChangeState.preLaneChange
  assert dh.lane_change_hint == LaneChangeHint.ONCE_PER_SIGNAL
  dh.update(_cs(left=False), True, 0.0)  # signal released
  assert dh.lane_change_hint == LaneChangeHint.NONE


def test_hint_values_match_cereal(DH):
  from openpilot.cereal import custom
  from openpilot.selfdrive.controls.lib import desire_helper
  H = custom.ModelDataV2SP.LaneChangeHint
  assert desire_helper.LaneChangeHint.NONE == H.none
  assert desire_helper.LaneChangeHint.NARROW_LANE == H.narrowLane
  assert desire_helper.LaneChangeHint.ONCE_PER_SIGNAL == H.oncePerSignal
  msg = custom.ModelDataV2SP.new_message()
  msg.laneChangeHint = int(desire_helper.LaneChangeHint.NARROW_LANE)
  assert msg.laneChangeHint == "narrowLane"


def test_hint_alerts_exist():
  pytest.importorskip("msgq")  # needs the device build
  from openpilot.cereal import custom
  from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, ET
  N = custom.OnroadEventSP.EventName
  for name in (N.laneChangeNarrowLaneLeft, N.laneChangeNarrowLaneRight, N.laneChangeOncePerSignal):
    alert = EVENTS_SP[name][ET.WARNING]
    assert alert.alert_text_1 and len(alert.alert_text_1) <= 48


# ---------- Highway Smoothing ----------

def test_level_to_gain():
  assert level_to_gain(0) == 1.0 and level_to_gain(None) == 1.0 and level_to_gain(11) == 1.0
  assert level_to_gain(10) == pytest.approx(0.1)
  assert 1.0 > level_to_gain(1) > level_to_gain(5) > level_to_gain(10)


def _jitter(n=3000, seed=0):
  rng = np.random.default_rng(seed)
  # small corrections on a straight road: 3 sigma * 30^2 = ~0.14 m/s^2, below the 0.25 m/s^2 gate
  return 0.00005 * rng.standard_normal(n)


def test_hs_large_corrections_are_not_smoothed():
  # corrections well above the gate (e.g. evasive steering) must pass through unchanged
  c = 0.0008 * np.random.default_rng(1).standard_normal(3000)
  out = _run_hs(c, 30.0, level_to_gain(10))
  assert np.std(out[1000:]) > 0.9 * np.std(c[1000:])


def _run_hs(curv, v, gain, bypass=False):
  hs = HighwaySmoothing()
  return np.array([hs.update(c, v, True, gain, bypass) for c in curv])


def test_hs_off_is_identity():
  c = _jitter()
  assert np.array_equal(_run_hs(c, 30.0, level_to_gain(0)), c)


def test_hs_reduces_small_corrections_at_highway_speed():
  c = _jitter()
  out = _run_hs(c, 30.0, level_to_gain(10))
  assert np.std(out[1000:]) < 0.5 * np.std(c[1000:])


def test_hs_inactive_at_low_speed():
  c = _jitter()
  assert np.allclose(_run_hs(c, 10.0, level_to_gain(10)), c)


def test_hs_bypass_when_blinking():
  c = _jitter()
  assert np.allclose(_run_hs(c, 30.0, level_to_gain(10), bypass=True), c)


def test_hs_follows_a_real_curve():
  c = np.concatenate([np.zeros(500), np.full(1500, 0.002)])  # 0.002 1/m at 30 m/s = 1.8 m/s^2 lateral
  out = _run_hs(c, 30.0, level_to_gain(10))
  assert out[-1] == pytest.approx(0.002, rel=0.05)


def test_hs_not_lat_active_passthrough():
  hs = HighwaySmoothing()
  assert hs.update(0.01, 30.0, False, 0.1, False) == 0.01


# ---------- Lead Approach Buffer ----------

def _lead(d, v, a=0.0, radar=False, prob=0.95, status=True):
  return SimpleNamespace(status=status, radar=radar, modelProb=prob, dRel=d, vLead=v, aLeadK=a)


def test_lab_inactive_returns_none():
  lab = LeadApproachBuffer(DT_MDL)
  assert lab.step(False, _lead(30, 10), 25.0, 1.25) is None


def test_lab_no_lead_returns_none():
  lab = LeadApproachBuffer(DT_MDL)
  assert lab.step(True, None, 25.0, 1.25) is None
  assert lab.step(True, _lead(30, 10, status=False), 25.0, 1.25) is None


def test_lab_low_confidence_vision_lead_ignored():
  lab = LeadApproachBuffer(DT_MDL)
  assert lab.step(True, _lead(40, 10, prob=0.5), 25.0, 1.25) is None


def test_lab_closing_lead_increases_follow_gradually():
  lab = LeadApproachBuffer(DT_MDL)
  outs = [lab.step(True, _lead(45, 15, a=-1.0), 25.0, 1.25) for _ in range(40)]
  vals = [o for o in outs if o is not None]
  assert vals and all(1.25 < v <= MAX_FOLLOW for v in vals)
  steps = np.diff([1.25] + vals)
  assert np.all(steps <= 1.0 * DT_MDL + 1e-9)  # rate limited
  assert max(vals) <= 1.25 + 0.162 + 0.216 + 1e-9


def test_lab_never_below_base_and_releases():
  lab = LeadApproachBuffer(DT_MDL)
  for _ in range(40):
    lab.step(True, _lead(45, 15, a=-1.0), 25.0, 1.25)
  outs = [lab.step(True, _lead(80, 30), 25.0, 1.25) for _ in range(100)]  # lead pulls away
  assert outs[-1] is None
  assert all(o is None or o > 1.25 for o in outs)


def test_lab_far_lead_no_change():
  lab = LeadApproachBuffer(DT_MDL)
  assert lab.step(True, _lead(200, 20), 25.0, 1.25) is None


def test_dt_ctrl_sane():
  assert math.isclose(DT_CTRL, 0.01)
