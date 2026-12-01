"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

What lane change logic should do when the car reports its blind spot signal as *not available*
(e.g. Tesla HW2.5 DAS sends SNA off-highway). A real warning from the car always blocks.
"""
from dataclasses import dataclass


class BsmUnavailablePolicy:
  BLOCK = 0          # stock: unavailable is treated as occupied
  NUDGE = 1          # allow, but only with a steering nudge from the driver
  AS_CONFIGURED = 2  # allow per the normal auto lane change setting (may be nudgeless)


@dataclass(frozen=True)
class BsmSide:
  block: bool        # lane change towards this side must be blocked
  force_nudge: bool  # lane change towards this side requires a steering nudge


def bsm_side(occupied: bool, unavailable: bool, policy: int) -> BsmSide:
  if not occupied:
    return BsmSide(block=False, force_nudge=False)
  if not unavailable:
    # real warning from the car
    return BsmSide(block=True, force_nudge=False)
  if policy == BsmUnavailablePolicy.NUDGE:
    return BsmSide(block=False, force_nudge=True)
  if policy == BsmUnavailablePolicy.AS_CONFIGURED:
    return BsmSide(block=False, force_nudge=False)
  return BsmSide(block=True, force_nudge=False)  # BLOCK and any unknown value


def read_policy(value) -> int:
  try:
    v = int(value)
  except (TypeError, ValueError):
    return BsmUnavailablePolicy.BLOCK
  return v if v in (BsmUnavailablePolicy.BLOCK, BsmUnavailablePolicy.NUDGE, BsmUnavailablePolicy.AS_CONFIGURED) \
    else BsmUnavailablePolicy.BLOCK
