"""
Lead Approach Buffer: gradually adds following time when closing in on a slower or braking lead.

Ported from StarPilot (openpilot/starpilot/longitudinal/lead_approach.py).
Copyright (c) firestar5683 and StarPilot contributors. MIT License.
Adapted for sunnypilot: enabled by param LeadApproachBuffer (default off); only ever INCREASES
the following time (max +0.162 s, +0.216 s extra for slow vision-only leads, capped at 3.0 s),
rate limited 1.0 s/s up and 0.6 s/s down. Returns None when inactive so the planner keeps its
normal personality-based following time.
"""
import math

TRIGGER_TIME = 4.5
FULL_TIME = 1.5
MAX_DELTA = 0.162
MAX_CLOSING_SPEED = 6.0
MAX_LEAD_BRAKE = 2.5
MIN_CLOSING_SPEED = 0.75
MIN_LEAD_BRAKE = 0.2
WINDOW_MIN = 6.0
WINDOW_GAIN = 0.35
RATE_UP = 1.0
RATE_DOWN = 0.60
VISION_MAX_EXTRA_DELTA = 0.216
VISION_SLOW_LEAD_SPEED = 20.0
VISION_GAP_BUFFER_MIN = 8.0
VISION_GAP_BUFFER_GAIN = 0.35
VISION_MIN_MODEL_PROB = 0.85
COMFORT_BRAKE = 2.5
STOP_DISTANCE = 6.0
MAX_FOLLOW = 3.0


def _clip(value: float, low: float, high: float) -> float:
  return min(max(value, low), high)


def target_follow(lead, speed: float, base_follow: float, reaction_t: float) -> float:
  """Desired following time for this frame (>= base_follow). `lead` is radarState.leadOne-like."""
  target = base_follow
  if lead is None or not lead.status:
    return target
  radar = bool(lead.radar)
  if not radar and lead.modelProb < VISION_MIN_MODEL_PROB:
    return target
  values = (lead.dRel, lead.vLead, lead.aLeadK, speed)
  if not all(math.isfinite(v) for v in values) or lead.dRel < 0 or speed < 0:
    return target
  lead_brake = max(0.0, -lead.aLeadK)
  closing_speed = max(0.0, speed - lead.vLead)
  if closing_speed < MIN_CLOSING_SPEED and lead_brake < MIN_LEAD_BRAKE:
    return target
  desired_gap = speed ** 2 / (2 * COMFORT_BRAKE) + base_follow * speed + STOP_DISTANCE - lead.vLead ** 2 / (2 * COMFORT_BRAKE)
  approach_window = max(WINDOW_MIN, WINDOW_GAIN * speed)
  if lead.dRel > desired_gap + approach_window:
    return target
  projected_closing_speed = closing_speed + 0.5 * lead_brake * reaction_t
  gap_to_follow = max(lead.dRel - desired_gap, 0.0)
  time_to_follow = gap_to_follow / max(projected_closing_speed, 0.1)
  time_factor = _clip((TRIGGER_TIME - time_to_follow) / (TRIGGER_TIME - FULL_TIME), 0.0, 1.0)
  closing_factor = _clip(closing_speed / MAX_CLOSING_SPEED, 0.0, 1.0)
  brake_factor = _clip(lead_brake / MAX_LEAD_BRAKE, 0.0, 1.0)
  delta = MAX_DELTA * _clip(0.55 * time_factor + 0.25 * closing_factor + 0.20 * brake_factor, 0.0, 1.0)
  if not radar:
    gap_deficit = max(desired_gap - lead.dRel, 0.0)
    gap_buffer = max(VISION_GAP_BUFFER_MIN, VISION_GAP_BUFFER_GAIN * speed)
    gap_factor = _clip(gap_deficit / gap_buffer, 0.0, 1.0)
    slow_lead_factor = _clip((VISION_SLOW_LEAD_SPEED - lead.vLead) / VISION_SLOW_LEAD_SPEED, 0.0, 1.0)
    delta += VISION_MAX_EXTRA_DELTA * _clip(0.40 * time_factor + 0.30 * gap_factor + 0.20 * slow_lead_factor +
                                            0.10 * closing_factor, 0.0, 1.0)
  return min(MAX_FOLLOW, base_follow + delta)


class LeadApproachBuffer:
  def __init__(self, dt: float, actuator_delay: float = 0.0):
    self.dt = dt
    self.reaction_t = max(actuator_delay, dt)
    self.effective: float | None = None

  def reset(self) -> None:
    self.effective = None

  def step(self, active: bool, lead, speed: float, base_follow: float) -> float | None:
    """Return the following time to use, or None to keep the planner's normal value."""
    if not active or not math.isfinite(base_follow) or not 0.5 <= base_follow <= MAX_FOLLOW:
      self.reset()
      return None
    current = max(base_follow, self.effective if self.effective is not None else base_follow)
    target = target_follow(lead, speed, base_follow, self.reaction_t)
    rate = RATE_UP if target > current else RATE_DOWN
    self.effective = max(base_follow, _clip(target, current - rate * self.dt, current + rate * self.dt))
    return self.effective if self.effective > base_follow else None
