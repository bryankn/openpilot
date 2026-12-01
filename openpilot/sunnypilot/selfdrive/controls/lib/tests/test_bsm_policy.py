import sys
import types
from types import SimpleNamespace

import pytest

from openpilot.sunnypilot.selfdrive.controls.lib.bsm_policy import BsmSide, BsmUnavailablePolicy as P, bsm_side, read_policy


@pytest.mark.parametrize("policy", [P.BLOCK, P.NUDGE, P.AS_CONFIGURED, 99])
def test_clear_never_blocks(policy):
  assert bsm_side(False, False, policy) == BsmSide(False, False)
  assert bsm_side(False, True, policy) == BsmSide(False, False)


@pytest.mark.parametrize("policy", [P.BLOCK, P.NUDGE, P.AS_CONFIGURED, 99])
def test_real_warning_always_blocks(policy):
  assert bsm_side(True, False, policy) == BsmSide(block=True, force_nudge=False)


def test_unavailable_per_policy():
  assert bsm_side(True, True, P.BLOCK) == BsmSide(block=True, force_nudge=False)
  assert bsm_side(True, True, P.NUDGE) == BsmSide(block=False, force_nudge=True)
  assert bsm_side(True, True, P.AS_CONFIGURED) == BsmSide(block=False, force_nudge=False)
  assert bsm_side(True, True, 99) == BsmSide(block=True, force_nudge=False)


@pytest.mark.parametrize("raw,expected", [(0, 0), (1, 1), (2, 2), ("2", 2), (None, 0), ("x", 0), (3, 0), (-1, 0)])
def test_read_policy(raw, expected):
  assert read_policy(raw) == expected


# ---- DesireHelper integration (Params stubbed so this runs without the compiled params module) ----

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


def _cs(left_bsm=False, torque=0.0):
  return SimpleNamespace(vEgo=25.0, leftBlinker=True, rightBlinker=False, leftBlindspot=left_bsm, rightBlindspot=False,
                         steeringPressed=torque != 0.0, steeringTorque=torque, brakePressed=False)


def _cs_sp(left_unavailable=False):
  return SimpleNamespace(leftBlindspotUnavailable=left_unavailable, rightBlindspotUnavailable=False)


def _run(DH, policy, timer, left_bsm, left_unavailable, torque=0.0, steps=40):
  from openpilot.cereal import log
  PARAMS.clear()
  PARAMS.update({"AutoLaneChangeTimer": timer, "LaneChangeBsmUnavailable": policy})
  dh = DH()
  # rising blinker edge needs one frame without blinker first
  off = SimpleNamespace(**{**vars(_cs()), "leftBlinker": False})
  dh.update(off, True, 0.0, carstate_sp=_cs_sp())
  states = []
  for _ in range(steps):  # 20 Hz -> 2 s
    dh.update(_cs(left_bsm, torque), True, 0.0, carstate_sp=_cs_sp(left_unavailable))
    states.append(dh.lane_change_state)
  return log.LaneChangeState.laneChangeStarting in states, dh


HALF_SECOND = 2
NUDGE_TIMER = 0


def test_no_blindspot_nudgeless_starts(DH):
  started, _ = _run(DH, P.BLOCK, HALF_SECOND, left_bsm=False, left_unavailable=False)
  assert started


@pytest.mark.parametrize("policy", [P.BLOCK, P.NUDGE, P.AS_CONFIGURED])
def test_real_warning_blocks_even_with_nudge(DH, policy):
  started, dh = _run(DH, policy, HALF_SECOND, left_bsm=True, left_unavailable=False, torque=1.0)
  assert not started and dh.bsm_left.block


def test_unavailable_block_policy_blocks(DH):
  started, dh = _run(DH, P.BLOCK, HALF_SECOND, left_bsm=True, left_unavailable=True, torque=1.0)
  assert not started and dh.bsm_left.block


def test_unavailable_nudge_policy_needs_nudge(DH):
  started, _ = _run(DH, P.NUDGE, HALF_SECOND, left_bsm=True, left_unavailable=True)
  assert not started
  started, dh = _run(DH, P.NUDGE, HALF_SECOND, left_bsm=True, left_unavailable=True, torque=1.0)
  assert started and not dh.bsm_left.block


def test_unavailable_as_configured_is_nudgeless(DH):
  started, dh = _run(DH, P.AS_CONFIGURED, HALF_SECOND, left_bsm=True, left_unavailable=True)
  assert started and not dh.bsm_left.block


def test_unavailable_as_configured_with_nudge_timer_still_needs_nudge(DH):
  started, _ = _run(DH, P.AS_CONFIGURED, NUDGE_TIMER, left_bsm=True, left_unavailable=True)
  assert not started


def test_without_carstate_sp_behaves_as_before(DH):
  from openpilot.cereal import log
  PARAMS.clear()
  PARAMS.update({"AutoLaneChangeTimer": HALF_SECOND, "LaneChangeBsmUnavailable": P.AS_CONFIGURED})
  dh = DH()
  dh.update(SimpleNamespace(**{**vars(_cs()), "leftBlinker": False}), True, 0.0)
  for _ in range(40):
    dh.update(_cs(left_bsm=True), True, 0.0)
  assert dh.lane_change_state != log.LaneChangeState.laneChangeStarting
