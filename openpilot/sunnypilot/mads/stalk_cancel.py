"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

A second cancel press (e.g. Tesla stalk up) turns MADS lateral off once longitudinal is already off.

The first cancel disengages longitudinal and leaves MADS lateral on. On Tesla the cruise state can drop
a few frames before DAS_accState reports the cancel, so a cancel only counts as "second" after
longitudinal has been off for LONG_OFF_GUARD_S. Braking also produces a cancel on Tesla, so presses
with the brake down are ignored (brake behaviour is handled by the steering-mode-on-brake setting).
"""

LONG_OFF_GUARD_S = 1.0


def cancel_press_disables_lateral(setting_on: bool, pressed: bool, mads_enabled: bool, selfdrive_enabled: bool,
                                  long_off_time_s: float, brake_pressed: bool) -> bool:
  return bool(setting_on and pressed and mads_enabled and not selfdrive_enabled
              and long_off_time_s >= LONG_OFF_GUARD_S and not brake_pressed)
