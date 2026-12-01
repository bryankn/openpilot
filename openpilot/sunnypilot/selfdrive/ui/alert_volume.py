"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

# MinAlertVolume param -> minimum playback volume (0..1).
# soundd scales volume with cabin noise; in a quiet EV cabin that ends up around 0.07,
# which can be hard to hear. A floor only ever makes alerts louder, never quieter.
MIN_ALERT_VOLUME_FLOORS = {
  0: 0.0,   # Automatic (stock behaviour)
  1: 0.2,   # Medium
  2: 0.45,  # Loud
  3: 1.0,   # Max
}


def min_alert_volume_floor(level) -> float:
  try:
    return MIN_ALERT_VOLUME_FLOORS.get(int(level), 0.0)
  except (TypeError, ValueError):
    return 0.0


def apply_volume_floor(volume: float, floor: float) -> float:
  return max(volume, floor)
