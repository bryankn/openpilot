"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""


def blindspot_warning(car_state, car_state_sp, left: bool) -> bool:
  """Whether the UI should show a blind spot warning for one side.

  carState.left/rightBlindspot also covers "signal not available" (e.g. Tesla SNA), which lane change
  logic must keep treating as blocked. For display, an unavailable signal is not a detected vehicle.
  """
  occupied = car_state.leftBlindspot if left else car_state.rightBlindspot
  unavailable = car_state_sp.leftBlindspotUnavailable if left else car_state_sp.rightBlindspotUnavailable
  return bool(occupied and not unavailable)
