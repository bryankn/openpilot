from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.adjacent_lane import adjacent_lane_available
from openpilot.sunnypilot.selfdrive.controls.lib.bsm_policy import BsmSide, bsm_side
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

class LaneChangeHint:
  # why an assisted lane change is held back by an optional sunnypilot setting (display only)
  NONE = 0
  NARROW_LANE = 1      # auto lane change waits for a wide enough adjacent lane; a nudge still works
  ONCE_PER_SIGNAL = 2  # one lane change already done with this turn signal


TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self)
    self.lane_turn_controller = LaneTurnController(self)
    self.lane_turn_direction = TurnDirection.none
    self.turn_frames = 0
    self.turn_repulse = 98
    self.bsm_left = BsmSide(block=False, force_nudge=False)
    self.bsm_right = BsmSide(block=False, force_nudge=False)
    self.lane_change_done_this_signal = False
    self.lane_change_hint = LaneChangeHint.NONE

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def adjacent_lane_wide_enough(self, model, direction) -> bool:
    if self.alc.min_lane_width_m <= 0.0:
      return True  # option off: unchanged behaviour
    if model is None:
      return False
    return adjacent_lane_available(model, -1 if direction == LaneChangeDirection.left else 1, self.alc.min_lane_width_m)

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False,
             carstate_sp=None, model=None):
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    v_ego = carstate.vEgo
    self.lane_change_hint = LaneChangeHint.NONE

    # sunnypilot: blind spot "not available" (e.g. Tesla SNA) handled per user policy; a real warning always blocks
    left_unavailable = bool(carstate_sp is not None and carstate_sp.leftBlindspotUnavailable)
    right_unavailable = bool(carstate_sp is not None and carstate_sp.rightBlindspotUnavailable)
    self.bsm_left = bsm_side(carstate.leftBlindspot, left_unavailable, self.alc.bsm_unavailable_policy)
    self.bsm_right = bsm_side(carstate.rightBlindspot, right_unavailable, self.alc.bsm_unavailable_policy)
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN
    if not one_blinker:
      self.lane_change_done_this_signal = False

    # Lane turn controller update
    self.lane_turn_controller.update_lane_turn(blindspot_left=carstate.leftBlindspot, blindspot_right=carstate.rightBlindspot,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=v_ego)
    self.lane_turn_direction = self.lane_turn_controller.get_turn_direction()

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = carstate.steeringPressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        side = self.bsm_left if self.lane_change_direction == LaneChangeDirection.left else self.bsm_right
        blindspot_detected = side.block
        force_nudge = side.force_nudge

        edge_detected = ((left_edge_detected and self.lane_change_direction == LaneChangeDirection.left) or
                         (right_edge_detected and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, edge_detected, carstate.brakePressed, torque_applied)

        # sunnypilot (optional, from StarPilot): auto lane change only into a wide enough adjacent lane
        auto_wanted = self.alc.auto_lane_change_allowed and not force_nudge
        auto_allowed = auto_wanted and self.adjacent_lane_wide_enough(model, self.lane_change_direction)
        # sunnypilot (optional): at most one assisted lane change until the turn signal is released
        once_blocked = self.alc.once_per_signal and self.lane_change_done_this_signal

        if once_blocked:
          self.lane_change_hint = LaneChangeHint.ONCE_PER_SIGNAL
        elif auto_wanted and not auto_allowed and not self.alc.lane_change_blocked:
          self.lane_change_hint = LaneChangeHint.NARROW_LANE

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
        elif (torque_applied or auto_allowed) and not self.alc.lane_change_blocked and not once_blocked:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0
          self.lane_change_done_this_signal = True

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        if lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active

    if self.lane_turn_direction != TurnDirection.none:
      self.turn_frames += 1
      self.desire = TURN_DESIRES[self.lane_turn_direction] if self.turn_frames % self.turn_repulse else log.Desire.none
    else:
      self.turn_frames = 0
      self.desire = log.Desire.none
      if self.lane_change_state == LaneChangeState.laneChangeStarting:
        if self.lane_change_direction == LaneChangeDirection.left:
          self.desire = log.Desire.laneChangeLeft
        elif self.lane_change_direction == LaneChangeDirection.right:
          self.desire = log.Desire.laneChangeRight

    self.alc.update_state()
