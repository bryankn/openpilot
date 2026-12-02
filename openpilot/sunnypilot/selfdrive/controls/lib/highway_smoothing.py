"""
Highway Smoothing: reduces small steering corrections on near-straight roads at highway speed.

Ported from StarPilot (openpilot/selfdrive/controls/lib/highway_correction_gain.py).
Copyright (c) firestar5683 and StarPilot contributors. MIT License.
Adapted for sunnypilot: setting HighwaySmoothingLevel 0 = off (default), 1..10 = strength (10 strongest).

The filter blends the requested curvature towards a slow baseline. It fades out automatically
in curves, for predicted curves, when blinking, steering, during lane changes, when the steering
command is limited, and below ~30 mph. With level 0 the requested curvature is returned unchanged.
"""
import math
from collections import deque

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL

BASELINE_TAU = 1.5                        # s
SPEED_OFF = 30.0 * CV.MPH_TO_MS
SPEED_ON = 40.0 * CV.MPH_TO_MS
CURVE_LEVEL_TAU = 3.0                     # s
LAT_ACCEL_ON = 0.25                       # m/s^2
LAT_ACCEL_OFF = 0.6                       # m/s^2
CURVE_LEVEL_BLEND = (0.15, 0.35)          # m/s^2
PREDICTION_HORIZONS = (1.5, 2.0)          # s
PREDICTED_CURVE_ON = 0.20                 # m/s^2
PREDICTED_CURVE_OFF = 0.45                # m/s^2
CURVE_DEVIATION_ON = 0.12                 # m/s^2
CURVE_DEVIATION_OFF = 0.30                # m/s^2
TIGHT_CURVE_ON = 1.5                      # m/s^2
TIGHT_CURVE_OFF = 2.0                     # m/s^2
ENVELOPE_HOLD = 2.0                       # s
ENVELOPE_RELEASE_RATE = 0.3               # m/s^2 per second
BYPASS_FADE_RATE = 2.0                    # per second
LIMIT_RECOVERY_RAMP = 0.4                 # s
MAX_LEVEL = 10
MIN_GAIN = 0.1                            # strongest smoothing (level 10) keeps 10% of the correction


def level_to_gain(level) -> float:
  """0 (off) -> 1.0 (no smoothing); 1..10 -> 0.91..0.1."""
  try:
    lv = int(level)
  except (TypeError, ValueError):
    return 1.0
  if not 1 <= lv <= MAX_LEVEL:
    return 1.0
  return 1.0 - (1.0 - MIN_GAIN) * lv / MAX_LEVEL


def _smoothstep(x: float, lo: float, hi: float) -> float:
  t = min(max((x - lo) / (hi - lo), 0.0), 1.0)
  return t * t * (3.0 - 2.0 * t)


def predicted_lateral_accels(t, velocity_x, yaw_rate) -> tuple[float, ...] | None:
  t, velocity_x, yaw_rate = (np.asarray(list(x), dtype=float) for x in (t, velocity_x, yaw_rate))
  if len(t) < 2 or len(t) != len(velocity_x) or len(t) != len(yaw_rate) or t[-1] < PREDICTION_HORIZONS[-1]:
    return None
  return tuple(float(np.interp(h, t, velocity_x) * np.interp(h, t, yaw_rate)) for h in PREDICTION_HORIZONS)


class _Envelope:
  def __init__(self):
    self.frame = 0
    self.peaks: deque[tuple[int, float]] = deque()
    self.value = 0.0

  def update(self, x: float) -> float:
    self.frame += 1
    while self.peaks and self.peaks[-1][1] <= x:
      self.peaks.pop()
    self.peaks.append((self.frame, x))
    while self.peaks[0][0] <= self.frame - ENVELOPE_HOLD / DT_CTRL:
      self.peaks.popleft()
    self.value = max(self.peaks[0][1], self.value - ENVELOPE_RELEASE_RATE * DT_CTRL)
    return self.value


class HighwaySmoothing:
  def __init__(self):
    self.alpha = DT_CTRL / (BASELINE_TAU + DT_CTRL)
    self.alpha_curve = DT_CTRL / (CURVE_LEVEL_TAU + DT_CTRL)
    self._prediction_model = None
    self._prediction = None
    self.reset()

  def predict(self, model) -> tuple[float, ...] | None:
    if model is not self._prediction_model:
      try:
        self._prediction = predicted_lateral_accels(model.position.t, model.velocity.x, model.orientationRate.z)
      except (AttributeError, ValueError):
        self._prediction = None
      self._prediction_model = model
    return self._prediction

  def reset(self, curvature: float = 0.0) -> None:
    self.baseline = curvature
    self.curve_level = curvature
    self.envelope = _Envelope()
    self.prediction_envelope = _Envelope()
    self.bypass_weight = 0.0
    self.weight = 0.0
    self.time_clear_of_limit: float | None = None
    self.limit_recovery = 1.0

  def update(self, curvature: float, v_ego: float, lat_active: bool, gain: float, bypass: bool,
             predicted: tuple[float, ...] | None = None, *, steering_limited: bool = False, actuator_delay_s: float = 0.0) -> float:
    if not lat_active or gain >= 1.0:
      self.reset(curvature)
      return curvature

    # tracked even when bypassed so fading in never steps the output
    self.baseline += self.alpha * (curvature - self.baseline)
    self.curve_level += self.alpha_curve * (curvature - self.curve_level)

    v2 = v_ego ** 2
    level = abs(self.curve_level) * v2
    in_curve = _smoothstep(level, *CURVE_LEVEL_BLEND)
    reference = in_curve * self.curve_level
    envelope = self.envelope.update(abs(curvature - reference) * v2)

    if predicted:
      gate = 1.0 - _smoothstep(envelope, LAT_ACCEL_ON, LAT_ACCEL_OFF)
      deviation = max(abs(p - reference * v2) for p in predicted)
      on = LAT_ACCEL_ON + in_curve * (PREDICTED_CURVE_ON - LAT_ACCEL_ON)
      off = LAT_ACCEL_OFF + in_curve * (PREDICTED_CURVE_OFF - LAT_ACCEL_OFF)
      gate *= 1.0 - _smoothstep(self.prediction_envelope.update(deviation), on, off)
    else:
      if self.prediction_envelope.frame:
        self.prediction_envelope = _Envelope()
      on = LAT_ACCEL_ON + in_curve * (CURVE_DEVIATION_ON - LAT_ACCEL_ON)
      off = LAT_ACCEL_OFF + in_curve * (CURVE_DEVIATION_OFF - LAT_ACCEL_OFF)
      gate = 1.0 - _smoothstep(envelope, on, off)
    gate *= 1.0 - _smoothstep(level, TIGHT_CURVE_ON, TIGHT_CURVE_OFF)

    step = BYPASS_FADE_RATE * DT_CTRL
    self.bypass_weight += min(max((0.0 if bypass else 1.0) - self.bypass_weight, -step), step)

    # leave the original request intact while limited and let delayed commands clear before blending back in
    if steering_limited:
      self.time_clear_of_limit = self.limit_recovery = 0.0
    elif self.time_clear_of_limit is not None:
      if math.isfinite(actuator_delay_s) and actuator_delay_s >= 0.0:
        target = max((self.time_clear_of_limit - actuator_delay_s) / LIMIT_RECOVERY_RAMP, 0.0)
        self.limit_recovery = min(target, self.limit_recovery + DT_CTRL / LIMIT_RECOVERY_RAMP, 1.0)
        self.time_clear_of_limit = None if self.limit_recovery == 1.0 else self.time_clear_of_limit + DT_CTRL
      else:
        self.time_clear_of_limit = self.limit_recovery = 0.0

    gain = min(max(gain, MIN_GAIN), 1.0)
    self.weight = self.bypass_weight * _smoothstep(v_ego, SPEED_OFF, SPEED_ON) * gate * self.limit_recovery
    k = 1.0 - self.weight * (1.0 - gain)
    if k >= 1.0:
      return curvature
    return self.baseline + k * (curvature - self.baseline)
