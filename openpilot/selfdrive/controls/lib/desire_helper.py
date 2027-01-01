from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
import numpy as np
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.overtake_traffic import _left_conflict
from openpilot.selfdrive.controls.lib.overtake_plan import overtake_request_distance
from collections import deque

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = log.Desire

LANE_CHANGE_SPEED_MIN = 30 * CV.KPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.

BLINKER_NONE = 0
BLINKER_LEFT = 1
BLINKER_RIGHT = 2
BLINKER_BOTH = 3

DESIRES = {
  LaneChangeDirection.none: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.none,
    LaneChangeState.laneChangeFinishing: log.Desire.none,
    LaneChangeState.laneChangeMerging: log.Desire.none,
  },
  LaneChangeDirection.left: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeLeft,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeLeft,
    LaneChangeState.laneChangeMerging: log.Desire.laneChangeLeft,
  },
  LaneChangeDirection.right: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeRight,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeRight,
    LaneChangeState.laneChangeMerging: log.Desire.laneChangeRight,
  },
}

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}


def _sample_lane_clearance(outside_lane, outside_probability, current_lane, road_edge):
  # KYD: compare the adjacent lane and road edge against the same reference point.
  timeline = ModelConstants.T_IDXS
  reference = np.interp(1.0, timeline, current_lane.y)
  nearby_lane = np.interp(1.0, timeline, outside_lane.y)
  near_edge, far_edge = (np.interp(t, timeline, road_edge.y) for t in (1.0, 2.0))
  edge_clearance = abs(reference - near_edge)
  return (min(abs(reference - nearby_lane), edge_clearance),
          edge_clearance, abs(reference - far_edge), outside_probability > 0.5)


class _LaneEvidence:
  # KYD: only move the signed counter when one observation persists.
  def __init__(self):
    self.counter = 0
    self._run = 0
    self.threshold = int(0.2 / DT_MDL)

  def update(self, detected: bool):
    self._run = max(0, self._run) + 1 if detected else min(0, self._run) - 1
    if self._run >= self.threshold:
      self.counter = max(self.counter + 1, 1)
    elif self._run <= -self.threshold:
      self.counter = min(self.counter - 1, -1)
    return max(0, self._run)


class DesireHelper:
  def __init__(self, CP=None):
    self.params = Params()
    self.frame = 0

    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.lane_change_delay = 0.0
    self.maneuver_type = "none"

    self.desire = log.Desire.none
    self.turn_direction = TurnDirection.none
    self.enable_turn_desires = True
    self.turn_desire_state = False
    self.desire_disable_count = 0
    self.turn_disable_count = 0

    self.lane_width_left = 0.0
    self.lane_width_right = 0.0
    self.lane_width_left_diff = 0.0
    self.lane_width_right_diff = 0.0
    self.distance_to_road_edge_left = 0.0
    self.distance_to_road_edge_right = 0.0
    self.distance_to_road_edge_left_far = 0.0
    self.distance_to_road_edge_right_far = 0.0

    self.lane_exist_left_count = _LaneEvidence()
    self.lane_exist_right_count = _LaneEvidence()
    self.lane_width_left_count = _LaneEvidence()
    self.lane_width_right_count = _LaneEvidence()
    self.road_edge_left_count = _LaneEvidence()
    self.road_edge_right_count = _LaneEvidence()

    self.available_left_lane = False
    self.available_right_lane = False
    self.available_left_edge = False
    self.available_right_edge = False

    self.lane_width_left_queue = deque(maxlen=int(1.0 / DT_MDL))
    self.lane_width_right_queue = deque(maxlen=int(1.0 / DT_MDL))

    self.lane_available_last = False
    self.edge_available_last = False
    self.lane_available_trigger = False
    self.lane_appeared = False
    self.lane_line_info = 0

    # Blinkers / ATC
    self.blinker_ignore = False
    self.driver_blinker_state = BLINKER_NONE
    self.navigation_blinker_state = BLINKER_NONE
    self.navigation_lane_change_count = 0
    self.last_navigation_command_index = 0
    self.atc_type = ""
    self.atc_active = 0

    self.auto_lane_change_enable = False
    self.next_lane_change = False
    self.blindspot_detected_counter = 0

    # Keep pulse
    self.keep_pulse_timer = 0.0

    self.laneChangeNeedTorque = 0
    self.laneChangeBsd = 0
    self.laneChangeDelay = 0.0
    self.modelTurnSpeedFactor = 0.0
    self.model_turn_speed = 0.0

    self.prev_desire_enabled = False
    self.desireLog = ""
    self.object_detected_count = 0

    self.cur_left_prob = 1.0   # laneLineProbs[1]
    self.cur_right_prob = 1.0  # laneLineProbs[2]
    self.current_lane_missing = False
    self.driver_request_consumed = False
    self.blinker_off_time = 0.
    self.blocked_atc_request = None
    self.opposite_torque_time = 0.
    self.cancel_torque_threshold = None
    if CP is not None and CP.brand == 'hyundai':
      from opendbc.car.hyundai.values import CarControllerParams
      self.cancel_torque_threshold = float(CarControllerParams(CP).STEER_THRESHOLD)
    self.lane_motion_history = deque(maxlen=20)
    self.last_lane_crossing = None
    self.lane_change_started_at = None
    self.lane_change_crossed = False
    self.maneuver_end_reason = ""

    self.overtake_advised = False
    self.overtake_signal_owner = -1
    self.overtake_test_enabled = False
    self.overtake_sim_lead = -1
    self.overtake_sim_frames = 0

    self.overtake_auto_enabled = False
    self.overtake_ready = False
    self.overtake_request = False
    self.overtake_engaged = False
    self.overtake_done = False
    self.overtake_request_frames = 0

  def _update_params_periodic(self):
    if self.frame % 10 == 1:
      self.overtake_auto_enabled = self.params.get_bool("AutomaticOvertakeEnabled")
    if self.frame % 100 == 0:
      self.laneChangeNeedTorque = self.params.get("LaneChangeRequiresTorque")
      self.laneChangeBsd = self.params.get("LaneChangeBlindspotPolicy")
      self.laneChangeDelay = self.params.get("LaneChangeDelaySec")
      self.modelTurnSpeedFactor = self.params.get("VisionTurnLookaheadSec")

  def _make_model_turn_speed(self, modeldata):
    if self.modelTurnSpeedFactor > 0:
      model_turn_speed = np.interp(self.modelTurnSpeedFactor,
                                   modeldata.velocity.t,
                                   modeldata.velocity.x) * CV.MS_TO_KPH * 1.2
      self.model_turn_speed = self.model_turn_speed * 0.9 + model_turn_speed * 0.1
    else:
      self.model_turn_speed = 200.0


  def _filter_lane_clearance(self, sample, history, line, width, edge, minimum, evidence_frames):
    clearance, near_edge, far_edge, line_present = sample
    line.update(line_present)
    history.append(clearance)
    mean_clearance = float(np.mean(history))
    width.update(mean_clearance > minimum)
    edge.update(near_edge > minimum)
    return (mean_clearance, history[-1] - history[0], near_edge, far_edge,
            width.counter > evidence_frames, edge.counter > evidence_frames and far_edge > minimum)

  def _check_lane_state(self, modeldata):
    # KYD: use the same smoothing and confirmation rules on both sides.
    lines = modeldata.laneLines
    probabilities = modeldata.laneLineProbs
    edges = modeldata.roadEdges
    left_sample, right_sample = (
      _sample_lane_clearance(lines[outer], probabilities[outer], lines[inner], edges[edge])
      for outer, inner, edge in ((0, 1, 0), (3, 2, 1))
    )
    minimum, evidence_frames = 2.5, int(0.2 / DT_MDL)

    (self.lane_width_left, self.lane_width_left_diff,
     self.distance_to_road_edge_left, self.distance_to_road_edge_left_far,
     self.available_left_lane, self.available_left_edge) = self._filter_lane_clearance(
      left_sample, self.lane_width_left_queue, self.lane_exist_left_count,
      self.lane_width_left_count, self.road_edge_left_count, minimum, evidence_frames)
    (self.lane_width_right, self.lane_width_right_diff,
     self.distance_to_road_edge_right, self.distance_to_road_edge_right_far,
     self.available_right_lane, self.available_right_edge) = self._filter_lane_clearance(
      right_sample, self.lane_width_right_queue, self.lane_exist_right_count,
      self.lane_width_right_count, self.road_edge_right_count, minimum, evidence_frames)
    self.cur_left_prob, self.cur_right_prob = probabilities[1], probabilities[2]

  def _check_desire_state(self, modeldata, carstate, maneuver_type):
    intents = modeldata.meta.desireState
    yaw_rate = modeldata.orientationRate.z
    self.turn_desire_state = (intents[1] + intents[2]) > .1

    # KYD: hold turn requests briefly after the model shows the turn winding down.
    finishing_turn = maneuver_type == "turn" and abs(carstate.steeringAngleDeg) > 80 and abs(yaw_rate[15]) < abs(yaw_rate[5])
    self.turn_disable_count = int(10. / DT_MDL) if finishing_turn else max(0, self.turn_disable_count - 1)


  def _update_driver_blinker(self, carstate):
    if getattr(carstate, "blinkerStalkSupported", False):
      stalk_valid = carstate.blinkerStalkValid and carstate.canValid
      left = stalk_valid and carstate.leftBlinkerStalk
      right = stalk_valid and carstate.rightBlinkerStalk
      # Both lamps may mean hazards even when a stalk is being held.
      driver_blinker_state = (BLINKER_LEFT * left + BLINKER_RIGHT * right
                              if not (carstate.leftBlinker and carstate.rightBlinker) else 0)
    else:
      driver_blinker_state = BLINKER_LEFT * carstate.leftBlinker + BLINKER_RIGHT * carstate.rightBlinker
    driver_blinker_changed = driver_blinker_state != self.driver_blinker_state
    self.driver_blinker_state = driver_blinker_state

    driver_desire_enabled = driver_blinker_state in [BLINKER_LEFT, BLINKER_RIGHT]
    if self.laneChangeNeedTorque < 0:
      driver_desire_enabled = False

    return driver_blinker_state, driver_blinker_changed, driver_desire_enabled

  def _update_lane_motion(self, modeldata):
    now = self.frame * DT_MDL
    if len(modeldata.laneLines) != 4 or len(modeldata.laneLineProbs) != 4:
      self.lane_motion_history.clear()
      self.last_lane_crossing = None
      return
    if not len(modeldata.laneLines[1].y) or not len(modeldata.laneLines[2].y):
      self.lane_motion_history.clear()
      self.last_lane_crossing = None
      return
    left = float(modeldata.laneLines[1].y[0])
    right = float(modeldata.laneLines[2].y[0])
    if (not np.isfinite([left, right, modeldata.laneLineProbs[1], modeldata.laneLineProbs[2]]).all() or
        min(modeldata.laneLineProbs[1], modeldata.laneLineProbs[2]) < .65 or not 2.6 < right-left < 4.4):
      self.lane_motion_history.clear()
      self.last_lane_crossing = None
      return
    center = (left+right)/2.
    history = self.lane_motion_history
    if len(history) >= 3:
      recent = list(history)[-3:]
      if all(p[1] > .6 and abs(p[2]) < 1.1 for p in recent) and center-recent[-1][1] < -1.8:
        self.last_lane_crossing = (now, BLINKER_LEFT)
        history.clear()
      elif all(p[1] < -.6 and abs(p[3]) < 1.1 for p in recent) and center-recent[-1][1] > 1.8:
        self.last_lane_crossing = (now, BLINKER_RIGHT)
        history.clear()
    history.append((now, center, left, right))

  def _lane_change_already_underway(self, direction):
    now = self.frame * DT_MDL
    if self.last_lane_crossing is not None:
      timestamp, side = self.last_lane_crossing
      if side == direction and now-timestamp < .8:
        return True
    history = self.lane_motion_history
    if len(history) < 5:
      return False
    current = history[-1]
    previous = next((p for p in history if .2 <= now-p[0] <= .5), None)
    if previous is None:
      return False
    sign = 1. if direction == BLINKER_LEFT else -1.
    near_line = abs(current[2] if direction == BLINKER_LEFT else current[3]) < 1.
    displacement = sign*(current[1]-previous[1])
    return near_line and displacement > .10 and displacement/(now-previous[0]) > .25

  def _end_maneuver(self, kisaNavigation, completed=False):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.turn_direction = TurnDirection.none
    self.maneuver_type = "none"
    self.desire = log.Desire.none
    self.lane_change_ll_prob = 1.
    self.lane_change_timer = self.lane_change_delay = self.keep_pulse_timer = 0.
    self.opposite_torque_time = 0.
    self.auto_lane_change_enable = self.next_lane_change = False
    self.navigation_lane_change_count = 0
    self.navigation_blinker_state = BLINKER_NONE
    self.driver_request_consumed = True
    self.blinker_ignore = True
    self.blocked_atc_request = (kisaNavigation.atcType, kisaNavigation.commandIndex)
    self.lane_change_started_at = None
    self.lane_change_crossed = False
    self.maneuver_end_reason = "completed" if completed else "cancelled"

  def _update_atc_blinker(self, kisaNavigation, v_ego, driver_blinker_state):
    # KYD: prioritize a held navigation lane change, then resolve driver and navigation conflicts.
    instruction = kisaNavigation.atcType
    command_id = kisaNavigation.commandIndex
    if self.blocked_atc_request == (instruction, command_id):
      self.atc_type = instruction
      self.navigation_lane_change_count = 0
      return BLINKER_NONE, False

    self.blocked_atc_request = None
    direction = self._navigation_blinker(kisaNavigation, instruction, command_id)
    if driver_blinker_state != BLINKER_NONE and direction not in (BLINKER_NONE, driver_blinker_state):
      direction = BLINKER_NONE
      self.atc_active = 2

    if driver_blinker_state == BLINKER_NONE:
      self.blinker_ignore = False
    if self.blinker_ignore:
      direction = BLINKER_NONE

    stable_instruction = self.atc_type == instruction
    self.atc_type = instruction
    return direction, stable_instruction and direction in (BLINKER_LEFT, BLINKER_RIGHT)

  def _navigation_blinker(self, navigation, instruction, command_id):
    if self.navigation_lane_change_count > 0:
      return self.navigation_blinker_state
    if command_id != self.last_navigation_command_index and navigation.commandName == "LANECHANGE":
      self.last_navigation_command_index = command_id
      self.navigation_lane_change_count = int(0.2 / DT_MDL)
      self.navigation_blinker_state = BLINKER_LEFT if navigation.commandArgument == "LEFT" else BLINKER_RIGHT
      return self.navigation_blinker_state

    directions = {
      "turn left": BLINKER_LEFT, "fork left": BLINKER_LEFT, "atc left": BLINKER_LEFT,
      "turn right": BLINKER_RIGHT, "fork right": BLINKER_RIGHT, "atc right": BLINKER_RIGHT,
    }
    direction = directions.get(instruction)
    if direction is None:
      self.atc_active = 0
      return BLINKER_NONE
    if self.atc_active == 2:
      return BLINKER_NONE

    self.atc_active = 1
    if instruction in ("turn left", "turn right"):
      self.blinker_ignore = False
    return direction

  def _classify_maneuver_type(self, blinker_state, carstate, old_type):
    if blinker_state == BLINKER_NONE:
      return "none"
    if blinker_state == BLINKER_LEFT:
      evidence = self.lane_exist_left_count.counter
      adjacent_space = self.available_left_lane or self.available_left_edge
      probability = self.cur_left_prob
      far_edge = self.distance_to_road_edge_left_far
    else:
      evidence = self.lane_exist_right_count.counter
      adjacent_space = self.available_right_lane or self.available_right_edge
      probability = self.cur_right_prob
      far_edge = self.distance_to_road_edge_right_far

    # KYD: keep the current maneuver when the score suggests a turn but the edge is close.
    speed_kph = carstate.vEgo * CV.MS_TO_KPH
    slow = speed_kph < 40.0
    cues = (
      speed_kph < 30.0 or (slow and carstate.aEgo < -1.0),
      slow and not adjacent_space,
      slow and evidence < int(0.5 / DT_MDL),
      self.turn_desire_state,
    )
    navigation_bias = {
      "turn left": 2, "turn right": 2,
      "fork left": -2, "fork right": -2, "atc left": -2, "atc right": -2,
    }.get(self.atc_type, 0)
    self.current_lane_missing = probability < 0.3
    if sum(map(bool, cues)) + navigation_bias < 2:
      return "lane_change"
    return "turn" if far_edge > 4.0 else old_type

  def _clear_maneuver_directions(self):
    # KYD: inactivity, timeout, and inhibition all clear the active directions.
    self.lane_change_state, self.lane_change_direction = LaneChangeState.off, LaneChangeDirection.none
    self.turn_direction, self.maneuver_type = TurnDirection.none, "none"

  def _apply_turn_request(self, blinker, requested, carstate):
    next_maneuver = self._classify_maneuver_type(blinker, carstate, self.maneuver_type) if requested else "none"
    state = self.lane_change_state
    if (self.maneuver_type, next_maneuver) == ("lane_change", "turn") and state not in (
      LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting,
    ):
      self.maneuver_type, self.lane_change_state = "turn", LaneChangeState.off
    elif state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.maneuver_type = next_maneuver

    turn_requested = requested and self.maneuver_type == "turn" and self.enable_turn_desires
    if not turn_requested:
      self.turn_direction = TurnDirection.none
      return False
    self.lane_change_state = LaneChangeState.off
    if self.turn_disable_count > 0:
      self.turn_direction, self.lane_change_direction = TurnDirection.none, LaneChangeDirection.none
    else:
      direction = TurnDirection.turnLeft if blinker == BLINKER_LEFT else TurnDirection.turnRight
      self.turn_direction = self.lane_change_direction = direction
    return True

  def _observe_overtake(self, cs, radar, lateral_active, busy, follow_time=0.):
    """Check left-side evidence for diagnostics and the automatic request."""
    self.overtake_ready = False
    self.desireLog = self.desireLog.partition(" | SIM-L:")[0]
    if not (self.overtake_test_enabled or self.overtake_auto_enabled) or not self.overtake_advised:
      self.overtake_sim_frames = 0
      self.overtake_sim_lead = -1
      return

    lead = radar.leadOne
    if self.overtake_sim_lead != lead.radarTrackId:
      self.overtake_sim_frames = 0
      self.overtake_sim_lead = lead.radarTrackId

    if busy or self.lane_change_state != LaneChangeState.off or self.turn_direction != TurnDirection.none:
      reason = "existing_request"
    elif not lateral_active or not cs.canValid or self.desire_disable_count > 0:
      reason = "inactive"
    elif str(cs.gearShifter) != "drive" or cs.doorOpen or cs.seatbeltUnlatched:
      reason = "vehicle_guard"
    elif not cs.blinkerStalkSupported or not cs.blinkerStalkValid or cs.leftBlinker or cs.rightBlinker:
      reason = "indicator_busy_or_unknown"
    elif not (lead.present and lead.radar and lead.radarTrackId >= 0 and lead.modelProb >= .9 and
              max(15., cs.vEgo) <= lead.dRel <= overtake_request_distance(cs.vEgo, lead.vLead, follow_time)):
      reason = "lead_unreliable"
    elif not 70 / 3.6 <= cs.vEgo <= 130 / 3.6:
      reason = "speed"
    elif cs.steeringPressed or cs.gasPressed or cs.brakePressed or cs.leftBlinkerStalk or cs.rightBlinkerStalk:
      reason = "driver_override"
    elif cs.leftLaneLine // 10 == 2:
      reason = "yellow_boundary"
    elif cs.leftLaneLine != 10 or not self.available_left_lane:
      reason = "left_lane_unavailable"
    elif cs.leftBlindspot or self.blindspot_detected_counter > 0:
      reason = "blindspot"
    elif not cs.oemLaneChangeStateValid or not cs.leftOemLaneChangeReady:
      reason = "oem_not_ready"
    else:
      reason = _left_conflict((*radar.frontRadarLeadsLeft, *radar.leadsLeft), cs.vEgo)
      # Missing rear tracks cannot establish clearance. Reject the ambiguous 25 m plateau too.
      if not reason and not any(v.present and v.radar and v.radarTrackId >= 0 and -100 <= v.dRel < -25
                                and 1.8 <= abs(v.dPath) <= 5. for v in radar.leadsLeft):
        reason = "rear_unverified"
      if not reason and not self.overtake_auto_enabled and (self.laneChangeNeedTorque > 0 or self.next_lane_change):
        reason = "torque_required"

    if reason:
      self.overtake_sim_frames = 0
      state = "blocked:" + reason
    else:
      # Observation mode reports its own one-second wait. Automatic mode uses the planner countdown.
      state = "would_start" if self.overtake_auto_enabled or self.overtake_sim_frames >= int(1. / DT_MDL) else "preLaneChange"
      self.overtake_sim_frames += 1
    self.desireLog += " | SIM-L:" + state
    self.overtake_ready = self.overtake_auto_enabled and state == "would_start"

  def _update_overtake_request(self, driver_blinker_state):
    if not self.overtake_advised:
      self.overtake_done = False  # 조언이 꺼져야 다음 요청 허용

    if (not self.overtake_auto_enabled or not self.overtake_advised or self.overtake_done
        or driver_blinker_state != BLINKER_NONE):
      if self.overtake_request and self.overtake_engaged:
        self.overtake_done = True
      self.overtake_request = self.overtake_engaged = False
      self.overtake_request_frames = 0
      return

    if not self.overtake_request:
      if self.overtake_ready:
        self.overtake_request = True
        self.overtake_request_frames = 0
      return

    self.overtake_request_frames += 1
    state = self.lane_change_state
    if state != LaneChangeState.off:
      self.overtake_engaged = True
    elif self.overtake_engaged:  # 완료/취소로 off 복귀
      self.overtake_request = self.overtake_engaged = False
      self.overtake_done = True
      return
    if (state in (LaneChangeState.off, LaneChangeState.preLaneChange)
        and self.overtake_request_frames > int(5. / DT_MDL)):  # 5초 내 시작 못 하면 포기
      self.overtake_request = self.overtake_engaged = False
      self.overtake_done = True

  def _advance_lane_change(self, carstate, navigation, blinker, model_probability, eligible,
                           lane_visible, gap_available, edge_transition, yellow_boundary,
                           driver_requested, automatic_request, ignore_bsd, block_bsd):
    # KYD: evaluate permission while waiting, then finish the model lane-line transition.
    state = self.lane_change_state
    if state == LaneChangeState.off:
      if eligible and not self.prev_desire_enabled:
        evidence = self.lane_exist_left_count if blinker == BLINKER_LEFT else self.lane_exist_right_count
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_ll_prob, self.lane_change_delay = 1.0, self.laneChangeDelay
        self.auto_lane_change_enable = not (evidence.counter > 0 or gap_available)
        self.next_lane_change = False
      return

    if state == LaneChangeState.preLaneChange:
      leftward = blinker == BLINKER_LEFT
      self.lane_change_direction = LaneChangeDirection.left if leftward else LaneChangeDirection.right
      evidence = self.lane_exist_left_count if leftward else self.lane_exist_right_count
      torque_toward_lane = carstate.steeringTorque > 0 if leftward else carstate.steeringTorque < 0
      driver_torque = carstate.steeringPressed and torque_toward_lane
      side_occupied = carstate.leftBlindspot if leftward else carstate.rightBlindspot
      if not lane_visible or evidence.counter < int(2.0 / DT_MDL):
        self.auto_lane_change_enable = True
      if side_occupied and not ignore_bsd:
        self.blindspot_detected_counter = int(1.5 / DT_MDL)

      if not eligible:
        self.lane_change_state, self.lane_change_direction = LaneChangeState.off, LaneChangeDirection.none
        return
      if yellow_boundary or not ((gap_available and self.lane_change_delay == 0) or edge_transition):
        return
      if self.blindspot_detected_counter > 0 and not ignore_bsd:
        may_start = driver_torque and not block_bsd
      elif self.laneChangeNeedTorque > 0 or self.next_lane_change:
        may_start = driver_torque
      else:
        may_start = driver_requested or driver_torque or automatic_request or edge_transition
      if may_start:
        self.lane_change_state = LaneChangeState.laneChangeStarting
      return

    if state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeMerging):
      visibility = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
      self.lane_change_ll_prob = visibility
      if 0.01 <= visibility < 0.1:
        self.lane_change_state = LaneChangeState.laneChangeMerging
      if visibility < 0.01 and model_probability < 0.02:
        self.lane_change_state = LaneChangeState.laneChangeFinishing
    elif state == LaneChangeState.laneChangeFinishing:
      visibility = min(self.lane_change_ll_prob + DT_MDL, 1.0)
      self.lane_change_ll_prob = visibility
      if visibility > 0.99:
        self.lane_change_direction = LaneChangeDirection.none
        self._end_maneuver(navigation, completed=True)

  def update(self, carstate, modeldata, lateral_active, lane_change_prob, kisaNavigation, radarState, *,
             pass_advised: bool = False, overtake_lamp_lead: int = -1, overtake_follow_time: float = 0.):
    # Advisory only. Lane change requests still come from the driver or ATC.
    self.overtake_advised = bool(pass_advised)
    self.frame += 1
    self._update_params_periodic()
    self._make_model_turn_speed(modeldata)

    self.navigation_lane_change_count = max(0, self.navigation_lane_change_count - 1)
    self.lane_change_delay = max(0.0, self.lane_change_delay - DT_MDL)
    self.blindspot_detected_counter = max(0, self.blindspot_detected_counter - 1)

    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    self._check_lane_state(modeldata)
    self._update_lane_motion(modeldata)
    previous_lane_change_state = self.lane_change_state
    if self.lane_change_started_at is not None and self.last_lane_crossing is not None:
      timestamp, side = self.last_lane_crossing
      expected = BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else BLINKER_RIGHT
      if timestamp >= self.lane_change_started_at and side == expected:
        self.lane_change_crossed = True

    self._check_desire_state(modeldata, carstate, self.maneuver_type)

    driver_blinker_state, driver_blinker_changed, driver_desire_enabled = self._update_driver_blinker(carstate)
    if driver_blinker_state == BLINKER_NONE:
      self.blinker_off_time += DT_MDL
      if self.blinker_off_time >= .3:
        self.driver_request_consumed = False
        self.blinker_ignore = False
    else:
      self.blinker_off_time = 0.


    ignore_bsd = (self.laneChangeBsd < 0)
    block_lanechange_bsd = (self.laneChangeBsd == 1)

    atc_blinker_state, atc_desire_enabled = self._update_atc_blinker(kisaNavigation, v_ego, driver_blinker_state)

    overtake_enabled = (self.overtake_request and driver_blinker_state == BLINKER_NONE
                        and atc_blinker_state == BLINKER_NONE)

    # Only veto an existing automatic request. Never initiate a maneuver from lamp feedback.
    if overtake_enabled and self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      lead = radarState.leadOne
      if not (self.overtake_auto_enabled and self.overtake_advised and lead.present and lead.radar
              and 0 <= overtake_lamp_lead == lead.radarTrackId == self.overtake_sim_lead
              and carstate.canValid and carstate.leftBlinker and not carstate.rightBlinker
              and carstate.blinkerStalkValid and not (carstate.leftBlinkerStalk or carstate.rightBlinkerStalk)):
        overtake_enabled = False

    active_change = self.lane_change_state in (LaneChangeState.laneChangeStarting,
                                               LaneChangeState.laneChangeMerging,
                                               LaneChangeState.laneChangeFinishing)
    if driver_desire_enabled and driver_blinker_changed and not active_change:
      kind = self._classify_maneuver_type(driver_blinker_state, carstate, self.maneuver_type)
      if kind == "lane_change" and self._lane_change_already_underway(driver_blinker_state):
        self.driver_request_consumed = True
        self.blocked_atc_request = (kisaNavigation.atcType, kisaNavigation.commandIndex)
    if self.driver_request_consumed and not active_change:
      overtake_enabled = False
      driver_desire_enabled = False
      atc_desire_enabled = False

    desire_enabled = driver_desire_enabled or atc_desire_enabled or overtake_enabled
    if driver_desire_enabled:
      blinker_state = driver_blinker_state
    elif overtake_enabled:
      blinker_state = BLINKER_LEFT
    else:
      blinker_state = atc_blinker_state

    lane_line_info = carstate.leftLaneLine if blinker_state == BLINKER_LEFT else carstate.rightLaneLine

    if desire_enabled:
      lane_exist_counter = self.lane_exist_left_count.counter if blinker_state == BLINKER_LEFT else self.lane_exist_right_count.counter
      lane_available = self.available_left_lane if blinker_state == BLINKER_LEFT else self.available_right_lane
      edge_available = self.available_left_edge if blinker_state == BLINKER_LEFT else self.available_right_edge
      self.lane_appeared = self.lane_appeared or lane_exist_counter == int(0.2 / DT_MDL)

      radar = radarState.leadLeft if blinker_state == BLINKER_LEFT else radarState.leadRight
      side_object_dist = radar.dRel + radar.vLead * 4.0 if radar.present else 255
      object_detected = side_object_dist < v_ego * 3.0
      if object_detected:
        self.object_detected_count = max(1, self.object_detected_count + 1)
      else:
        self.object_detected_count = min(-1, self.object_detected_count - 1)

      lane_line_info_edge_detect = (lane_line_info % 10 in [0, 5] and self.lane_line_info not in [0, 5])
      self.lane_line_info = lane_line_info % 10
    else:
      lane_exist_counter = 0
      lane_available = True
      edge_available = True
      self.lane_appeared = False
      self.lane_available_trigger = False
      self.object_detected_count = 0
      lane_line_info_edge_detect = False
      self.lane_line_info = lane_line_info % 10

    left_yellow_boundary = blinker_state == BLINKER_LEFT and lane_line_info // 10 == 2

    lane_change_available = (lane_available or edge_available) and lane_line_info < 20

    self.lane_available_trigger = False
    if blinker_state == BLINKER_LEFT:
      lane_width_diff = self.lane_width_left_diff
      distance_to_road_edge = self.distance_to_road_edge_left
      lane_width_side = self.lane_width_left
    else:
      lane_width_diff = self.lane_width_right_diff
      distance_to_road_edge = self.distance_to_road_edge_right
      lane_width_side = self.lane_width_right

    if lane_width_diff > 0.8 and (lane_width_side < distance_to_road_edge):
      self.lane_available_trigger = True

    edge_availabled = (not self.edge_available_last and edge_available)
    side_object_detected = self.object_detected_count > -0.3 / DT_MDL
    self.lane_appeared = self.lane_appeared and distance_to_road_edge < 4.0

    if self.navigation_lane_change_count > 0:
      auto_lane_change_blocked = False
      auto_lane_change_trigger = lane_change_available
    else:
      auto_lane_change_blocked = ((atc_blinker_state == BLINKER_LEFT) and (driver_blinker_state != BLINKER_LEFT))
      self.auto_lane_change_enable = self.auto_lane_change_enable and not auto_lane_change_blocked
      auto_lane_change_trigger = self.auto_lane_change_enable and edge_available and (self.lane_available_trigger or self.lane_appeared) and not side_object_detected
      self.desireLog = f"L:{self.auto_lane_change_enable},{auto_lane_change_blocked},E:{lane_available},{edge_available},A:{self.lane_available_trigger},{self.lane_appeared},{lane_width_diff:.1f},{lane_width_side:.1f},{distance_to_road_edge:.1f}={auto_lane_change_trigger}"


    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.desire_disable_count > 0:
      self._clear_maneuver_directions()
    elif not self._apply_turn_request(blinker_state, desire_enabled, carstate):
      self._advance_lane_change(carstate, kisaNavigation, blinker_state, lane_change_prob,
                                desire_enabled and not below_lane_change_speed, lane_available,
                                lane_change_available, lane_line_info_edge_detect, left_yellow_boundary,
                                driver_desire_enabled, auto_lane_change_trigger or overtake_enabled, ignore_bsd, block_lanechange_bsd)

    if (self.lane_change_state == LaneChangeState.laneChangeStarting and
        previous_lane_change_state == LaneChangeState.preLaneChange):
      self.lane_change_started_at = self.frame * DT_MDL
      self.lane_change_crossed = False
      self.maneuver_end_reason = ""

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    self.lane_available_last = lane_available
    self.edge_available_last = edge_available

    self.prev_desire_enabled = desire_enabled

    # Match the ongoing maneuver, even if the stalk has already been released.
    direction = self.lane_change_direction
    if self.turn_direction == TurnDirection.turnLeft:
      direction = LaneChangeDirection.left
    elif self.turn_direction == TurnDirection.turnRight:
      direction = LaneChangeDirection.right
    opposite = ((direction == LaneChangeDirection.left and carstate.steeringTorque < 0.) or
                (direction == LaneChangeDirection.right and carstate.steeringTorque > 0.))
    maneuver_active = self.lane_change_state != LaneChangeState.off or self.turn_direction != TurnDirection.none
    torque = abs(carstate.steeringTorque)
    weak_opposite = (opposite and self.cancel_torque_threshold is not None and
                     torque >= .4*self.cancel_torque_threshold)
    self.opposite_torque_time = self.opposite_torque_time+DT_MDL if maneuver_active and weak_opposite else 0.
    strong_opposite = (opposite and (carstate.steeringPressed or
                       (self.cancel_torque_threshold is not None and torque >= self.cancel_torque_threshold)))
    if maneuver_active and (strong_opposite or self.opposite_torque_time >= .1):
      # Countersteering after crossing ends the assist in the current lane; it
      # never requests a return to the original lane.
      completed = self.lane_change_crossed or self.lane_change_state == LaneChangeState.laneChangeFinishing
      self._end_maneuver(kisaNavigation, completed=completed)

    if self.turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.turn_direction]
      self.lane_change_direction = self.turn_direction
    else:
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeMerging):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none

    # Report the original confirmed lead for the lamp only. Never use this to authorize steering.
    if (self.lane_change_state == LaneChangeState.off or self.turn_direction != TurnDirection.none
        or self.lane_change_direction == LaneChangeDirection.right or driver_desire_enabled or atc_desire_enabled):
      self.overtake_signal_owner = -1
    elif previous_lane_change_state == LaneChangeState.off:
      self.overtake_signal_owner = (overtake_lamp_lead if overtake_enabled and
                                    self.lane_change_state == LaneChangeState.preLaneChange else -1)

    self._observe_overtake(carstate, radarState, lateral_active, desire_enabled or driver_blinker_state != BLINKER_NONE,
                           overtake_follow_time)
    self._update_overtake_request(driver_blinker_state)
