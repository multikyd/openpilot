from collections import deque
import json
import math
import os
import re
import time

import numpy as np

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.hardware import PC
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.kisapilot.bump_approach import BumpApproach
from openpilot.selfdrive.kisapilot.reviewed_bump import ReviewedBump, load_reviewed_site
from openpilot.selfdrive.kisapilot.bump_learning import BumpMemory, BumpPassage, MIN_LEARNED_SPEED, MAX_BUMP_SPEED
from openpilot.selfdrive.kisapilot.manual_stop_line import ManualStopLineMemory
from openpilot.selfdrive.kisapilot.nav_clock import sync_navigation_clock
from openpilot.selfdrive.kisapilot.nav_source import fresh_section_average, section_target
from openpilot.selfdrive.kisapilot.section_preview import section_preview
from openpilot.selfdrive.kisapilot.signal_memory import SignalMemory, GREEN, blank as blank_signal
from openpilot.selfdrive.kisapilot.tbt_blinker import TbtBlinker
from openpilot.selfdrive.kisapilot.turn_progress import TurnProgress
from openpilot.selfdrive.kisapilot.route_curve import route_target
from openpilot.selfdrive.kisapilot.turn_speed import TurnSpeed, lane_numbers, reserved_lane_hint, turn_factor, turn_target
from openpilot.selfdrive.modeld.constants import ModelConstants
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.values import Buttons

# KYD: Keep the navigation app codes and their existing HUD and control meanings.
_MANEUVER_BY_CODE = {
  code: (label, modifier, action)
  for label, modifier, action, codes in (
    ('turn', 'left', 1, (12,)),
    ('turn', 'sharp left', 1, (16,)),
    ('turn', 'right', 2, (13,)),
    ('turn', 'sharp right', 2, (19,)),
    ('off ramp', 'slight left', 3, (102, 105, 112, 115)),
    ('off ramp', 'slight right', 4, (101, 104, 111, 114)),
    ('fork', 'left', 3, (7, 44, 17, 75, 76, 118)),
    ('fork', 'right', 4, (6, 43, 73, 74, 123, 124, 117)),
    ('rotary', 'slight right', 5, (131, 132)),
    ('rotary', 'slight left', 5, (140, 141)),
    ('rotary', 'right', 5, (133,)),
    ('rotary', 'sharp right', 5, (134, 135)),
    ('rotary', 'sharp left', 5, (136, 137, 138)),
    ('rotary', 'left', 5, (139,)),
    ('rotary', 'straight', 5, (142,)),
    ('turn', 'uturn', 7, (14,)),
    ('arrive', 'straight', 8, (201,)),
    ('notification', 'straight', 0, (51, 52, 53, 54, 55)),
    ('', '', 6, (153, 154, 249)),
  )
  for code in codes
}

# KYD: Keep the app field names at the packet boundary.
_SAFETY_FIELD_DEFAULTS = (
  ('nSdiType', -1),
  ('nSdiSpeedLimit', 0),
  ('nSdiSection', -1),
  ('nSdiDist', -1),
  ('nSdiBlockType', -1),
  ('nSdiBlockSpeed', 0),
  ('nSdiBlockDist', 0),
  ('nSdiPlusType', -1),
  ('nSdiPlusSpeedLimit', 0),
  ('nSdiPlusDist', 0),
  ('nSdiPlusBlockType', -1),
  ('nSdiPlusBlockSpeed', 0),
  ('nSdiPlusBlockDist', 0),
)


_TURN_FIELDS = (
  ("nTBTDist", "nTBTDist", int, 0),
  ("nTBTTurnType", "nTBTTurnType", int, -1),
  ("szTBTMainText", "szTBTMainText", str, ""),
  ("szNearDirName", "szNearDirName", str, ""),
  ("szFarDirName", "szFarDirName", str, ""),
  ("nTBTNextRoadWidth", "nTBTNextRoadWidth", int, 0),
  ("nTBTDistNext", "nTBTDistNext", int, 0),
  ("nTBTTurnTypeNext", "nTBTTurnTypeNext", int, -1),
  ("szTBTMainTextNext", "szTBTMainText", None, ""),
  ("nGoPosDist", "nGoPosDist", int, 0),
  ("nGoPosTime", "nGoPosTime", int, 0),
  ("szPosRoadName", "szPosRoadName", str, ""),
)


class NavigationGuidance:
  def __init__(self):
    self.route_preview = None
    self.params = Params()
    self.tbt_blinker = TbtBlinker()
    self.tbt_blinker_stamp = 0.
    self.signal_params = Params('/dev/shm/params')
    self.signal_memory = SignalMemory(self.params.get('LearnedSignalCycles'), learn=not PC and 'REPLAY' not in os.environ)
    self.manual_stop_lines = ManualStopLineMemory(self.params.get("SavedStopLines"))
    self.manual_bookmark_time = None
    self.manual_target_active = False
    self.signal_display = blank_signal()
    self.signal_update_time = self.signal_save_time = 0.
    self.signal_vision = {}
    self.signal_lane_points = []
    self.sharp_turn_speed_active = False
    self.bump_memory = BumpMemory(self.params.get("LearnedBumpLocations"))
    self.bump_display = None
    self.bump_passage = BumpPassage()
    self.reviewed_site = ReviewedBump(load_reviewed_site(self.params.get("DongleId")))
    self.reviewed_notice = None
    self.bump_save_time = 0.0
    self.bump_button_last = 0

    self._initialize_road_packet()
    self._initialize_position_tracking()
    self._initialize_assistance()

    self.update_params()

  def _initialize_road_packet(self):
    # KYD: Initialize the route and safety packet fields together.
    self.nRoadLimitSpeed = self.nRoadLimitSpeed_last = 30
    self.nRoadLimitSpeed_counter = 0
    self.guidance_level = self.active_count = self.active_sdi_count = self.active_kisa_count = 0
    self.active_sdi_count_max = 200
    for key, default in _SAFETY_FIELD_DEFAULTS:
      setattr(self, key, 0 if key in ("nSdiDist", "nSdiSection") else default)
    for attr, _, _, default in _TURN_FIELDS:
      setattr(self, attr, default)
    self.navi_highway_stamp = self.road_limit_stamp = None
    self.road_limit_raw = 0
    self.roadcate = 8
    self.goalPosX = self.goalPosY = 0.0
    self.szGoalName = ""
    self.navigation_packet_stamp = None
    self.section_average = None
    self.section_camera = False

  def _initialize_position_tracking(self):
    self.curve_fix = None
    self.curve_fix_stamp = 0.
    self.vpPosPointLat = self.vpPosPointLon = self.vpPosPointLatNavi = self.vpPosPointLonNavi = 0.0
    self.nPosSpeed = self.nPosAngle = self.nPosAnglePhone = 0.0
    self.bearing_offset = self.bearing_measured = self.bearing = 0.0
    self.phone_gps_accuracy = self.gps_accuracy_device = self.phone_latitude = self.phone_longitude = 0.0
    self.diff_angle_count = self.phone_gps_frame = 0
    self.last_calculate_gps_time = self.last_update_gps_time = self.last_update_gps_time_phone = self.last_update_gps_time_navi = 0
    self.gps_valid = False

  def _initialize_assistance(self):
    self.xSpdType = self.xTurnInfo = self.xTurnInfoNext = -1
    self.xSpdLimit = self.xSpdLimit_org = self.xSpdDist = self.xDistToTurn = self.xDistToTurnNext = self.totalDistance = 0
    self.navType = self.navTypeNext = "invalid"
    self.navModifier = self.navModifierNext = ""
    self.guidance_update_index = self.command_index = self.last_command_index = 0
    self.command_name = self.command_argument = ""
    self.traffic_light_q = deque(maxlen=20)
    self.traffic_light_count, self.traffic_state = -1, 0
    self.left_spd_sec = self.left_tbt_sec = 0
    self.left_sec = self.max_left_sec = self.distance_countdown_seconds = 100
    self.sdi_inform = self.atc_paused = self.gas_pressed_state = self.res_speed_override = False
    self.turn_progress = TurnProgress()
    self.turn_speed = TurnSpeed()
    self.atc_activate_count = self.gas_override_speed = self.cruise_button_last = 0
    self.desired_speed_vcruise = self.desired_speed_vcruise_prev = 0
    self.source_last = "none"
    self.debugText = ""

  def update_params(self):
    bump_speed = float(self.params.get("BumpTargetKph"))
    self.autoNaviSpeedBumpSpeed = max(MIN_LEARNED_SPEED, min(MAX_BUMP_SPEED, bump_speed)) if bump_speed > 0 else 0.
    self.autoNaviSpeedBumpTime = float(self.params.get("BumpArrivalMarginSec"))
    self.bump_response_time = min(1.5, max(.8, float(self.params.get("LongitudinalDelaySec")) + .5))
    self.autoNaviSpeedCtrlEnd = float(self.params.get("EnforcementArrivalMarginSec"))
    self.autoNaviSpeedCtrlMode = self.params.get("NavSpeedControlScope")
    self.autoNaviSpeedSafetyFactor = float(self.params.get("EnforcementTargetPct")) * 0.01
    self.autoNaviSpeedDecelRate = self.params.get("NavSpeedDecelMps2")
    self.autoNaviCountDownMode = self.params.get("NavCountdownScope")
    self.turnSpeedControlMode= self.params.get("CurveSpeedSourceMode")
    self.mapTurnSpeedFactor= self.params.get("MapCurveTargetPct") * 0.01

    factor = self.params.get("NavTurnSpeedFactor", return_default=True)
    self.turn_speed_factor = turn_factor(factor)
    self.autoTurnMapChange = self.params.get("NavTurnMapDisplay")
    self.autoTurnControl = self.params.get("NavTurnAssistMode")
    self.autoTurnControlTurnEnd = self.params.get("NavTurnArrivalMarginSec")
    #self.autoNaviSpeedDecelRate = self.params.get("NavSpeedDecelMps2")
    self.autoCurveSpeedLowerLimit = int(self.params.get("CurveSpeedFloorKph"))
    self.is_metric = self.params.get_bool("IsMetric")
    self.autoRoadSpeedLimitOffset = self.params.get("RoadLimitOffsetKph")
    self.autoGasSync = self.params.get_bool("SyncSetSpeedOnAccelerator")


  def _read_companion_header(self, payload):
    if "guidanceIndex" in payload:
      index = payload.get("guidanceIndex")
      self.guidance_update_index = int(index or self.guidance_update_index + 1)

    if self.guidance_update_index % 60 == 0:
      epoch = payload.get("epochTime")
      if epoch is not None and not PC:
        sync_navigation_clock(int(epoch), payload.get("timezone", "Asia/Seoul"))

    if "commandName" not in payload:
      return
    self.command_index = self.guidance_update_index
    self.command_name, self.command_argument = (payload.get(key) for key in ("commandName", "commandArgument"))
    print(f"commandName = {self.command_name}, {self.command_argument}")

  def _write_companion_state(self, navigation, speed_kph):
    # KYD: Publish the command and vehicle position together for the companion app.
    navigation.commandIndex, navigation.commandName = int(self.command_index), self.command_name
    navigation.commandArgument, navigation.trafficState = self.command_argument, self.traffic_state

    navigation.xPosSpeed = float(speed_kph) #float(self.nPosSpeed)
    navigation.xPosAngle = float(self.bearing)
    navigation.xPosLat, navigation.xPosLon = float(self.vpPosPointLat), float(self.vpPosPointLon)

  def _update_cmd(self):
    if self.command_index != self.last_command_index:
      self.last_command_index = self.command_index
      command_handlers = {
        "DETECT": self._handle_detect_command,
      }

      handler = command_handlers.get(self.command_name)
      if handler:
        handler(self.command_argument)

    self.traffic_light_q.append((-1, -1, "none", 0.0))
    self.traffic_light_count -= 1
    if self.traffic_light_count < 0:
      self.traffic_light_count = -1
      self.traffic_state = 0

  def _handle_detect_command(self, payload):
    fields = payload.split(',')
    if len(fields) < 4:
      return

    lamp, column, row, confidence = (field.strip() for field in fields[:4])
    try:
      self.traffic_light(float(column), float(row), lamp, float(confidence))
    except ValueError:
      return
    self.traffic_light_count = int(0.5 / 0.1)

  def traffic_light(self, image_x, image_y, lamp, confidence):
    self.signal_vision = dict(ts=time.monotonic(), color=lamp, x=float(image_x), y=float(image_y),
                             confidence=float(confidence) / (100 if float(confidence) > 1 else 1))
    stop_weight = go_weight = stop_edge = go_edge = left_edge = 0
    stopping_lamps = ("Red Light", "Yellow Light")
    permissive_lamps = ("Green Light", "Left turn")
    for prev_x, prev_y, prev_lamp, _ in self.traffic_light_q:
      if not (abs(image_x - prev_x) < 0.2 and abs(image_y - prev_y) < 0.2):
        continue
      was_go = prev_lamp in permissive_lamps
      was_stop = prev_lamp in stopping_lamps
      if lamp in stopping_lamps:
        if was_go or was_stop:
          stop_weight += confidence
        if was_go:
          stop_edge += confidence
      elif lamp == "Green Light":
        if was_go or was_stop:
          go_weight += confidence
        if was_stop:
          go_edge += confidence
      elif lamp == "Left turn":
        if was_go:
          go_weight += confidence
        if was_stop:
          left_edge += confidence

    # KYD: A stop transition wins over a permissive transition for the same light.
    decisions = (
      (stop_edge > 0, 1),
      (go_edge > 0 and go_weight > stop_weight, 2),
      (left_edge > 0, 3),
      (stop_weight > 0, 1),
      (go_weight > 0, 2),
    )
    self.traffic_state = next((state for matches, state in decisions if matches), 0)
    self.traffic_light_q.append((image_x, image_y, lamp, confidence))


  def calculate_current_speed(self, distance_m, target_kph, settle_seconds, decel_mps2):
    target_mps = target_kph / 3.6
    braking_room = distance_m - target_mps * settle_seconds
    if braking_room <= 0:
      return target_kph
    # KYD: Keep the distance-based braking envelope and speed ceiling.
    speed_squared = target_mps ** 2 + 2 * decel_mps2 * braking_room
    allowed_mps = target_mps if speed_squared < 0 else math.sqrt(speed_squared)
    return max(target_kph, min(250, allowed_mps * 3.6))

  def calculate_bump_speed(self, left_dist, target, speed=None, now=None, channel='main'):
    settle_time = min(self.autoNaviSpeedBumpTime, 1.5)
    decel = min(self.autoNaviSpeedDecelRate * 1.25, 2.0)
    if speed is None:
      return self.calculate_current_speed(left_dist, target, settle_time, decel)
    if not hasattr(self, 'bump_approach'):
      self.bump_approach = BumpApproach()
    return self.bump_approach.update(time.monotonic() if now is None else now, left_dist, target, speed,
                                     decel, settle_time, getattr(self, 'bump_response_time', .8), channel,
                                     cruise_speed=getattr(self, '_bump_cruise_speed', None))

  def _update_tbt(self):
    no_maneuver = ("invalid", "", -1)
    self.navType, self.navModifier, self.xTurnInfo = _MANEUVER_BY_CODE.get(self.nTBTTurnType, no_maneuver)
    self.navTypeNext, self.navModifierNext, self.xTurnInfoNext = _MANEUVER_BY_CODE.get(self.nTBTTurnTypeNext, no_maneuver)
    # KYD: The app sends the next leg's distance relative to the current turn.
    if self.xTurnInfo > 0 and self.nTBTDist > 0:
      self.xDistToTurn = self.nTBTDist
    if self.xTurnInfoNext > 0 and self.nTBTDistNext > 0:
      self.xDistToTurnNext = self.nTBTDist + self.nTBTDistNext

  def _update_sdi(self):
    # KYD: Track section enforcement independently of the primary camera or bump.
    mode = self.autoNaviSpeedCtrlMode
    sections = (
      (self.nSdiBlockSpeed, self.nSdiBlockDist, self.nSdiBlockType),
      (self.nSdiPlusBlockSpeed, self.nSdiPlusBlockDist, self.nSdiPlusBlockType),
    )
    section = section_target(*sections) if mode > 0 else (0, 0)
    self.section_speed_limit, self.section_distance = section

    kind = self.nSdiType
    nominal = 0
    speed = distance = 0
    selected_kind = -1
    if kind in (0, 1, 2, 3, 4, 7, 8, 75, 76) and self.nSdiSpeedLimit > 0 and mode > 0:
      nominal = self.nSdiSpeedLimit
      selected_kind = kind
      if kind != 7 or mode >= 3:
        speed = nominal * self.autoNaviSpeedSafetyFactor
        distance = self.nSdiDist
    elif (self.nSdiPlusType == 22 or kind == 22) and self.roadcate > 1 and mode >= 2:
      nominal = None
      speed = self.autoNaviSpeedBumpSpeed
      distance = self.nSdiPlusDist if self.nSdiPlusType == 22 else self.nSdiDist
      selected_kind = 22

    if section[0] > 0:
      section_cap = section[0] * self.autoNaviSpeedSafetyFactor
      if speed <= 0 or section_cap <= speed:
        nominal, distance = section
        speed, selected_kind = section_cap, 4

    if nominal is not None:
      self.xSpdLimit_org = nominal
    self.xSpdLimit, self.xSpdDist, self.xSpdType = speed, distance, selected_kind

  def _road_limit_with_offset(self):
    offset = self.autoRoadSpeedLimitOffset
    if not self.is_metric:
      offset *= CV.KPH_TO_MPH
    return self.nRoadLimitSpeed + offset

  def _clear_inactive_guidance(self):
    # KYD: Clear route instructions when guidance is inactive.
    self.xSpdType, self.navType = -1, -1
    self.xTurnInfo, self.xTurnInfoNext = -1, -1
    self.nSdiType, self.nSdiBlockType, self.nSdiPlusBlockType = -1, -1, -1
    self.nTBTTurnType, self.nTBTTurnTypeNext = -1, -1
    self.roadcate, self.nGoPosDist = 8, 0

  def _expire_nav_guidance(self):
    # KYD: Keep passing-distance tolerances separate for speed and turn cues.
    limit_type = self.xSpdType
    distance = self.xSpdDist
    expired = distance < -250 if limit_type in (100, 101) else distance <= 0
    if limit_type < 0 or expired:
      self.xSpdType = -1
      self.xSpdDist = self.xSpdLimit = 0

    if self.xTurnInfo < 0 or self.xDistToTurn < -50:
      if self.xDistToTurn > 0:
        self.xDistToTurn = 0
      self.xTurnInfo = self.xTurnInfoNext = -1
      self.xDistToTurnNext = 0
      self.turn_speed.reset()

  def _live_plus_bump(self, now, v_ego):
    # The secondary navigation notice must be independent of the main camera.
    age = now - self.last_update_gps_time_navi
    if (self.guidance_level <= 1 or self.nSdiPlusType != 22 or not 0 <= age <= 3. or
        not math.isfinite(v_ego) or not math.isfinite(self.nSdiPlusDist) or self.nSdiPlusDist <= 0 or
        not math.isfinite(self.autoNaviSpeedBumpSpeed) or self.autoNaviSpeedBumpSpeed <= 0):
      return None
    distance = self.nSdiPlusDist - max(0., v_ego) * age
    # Keep a short crossing allowance; a sensor-confirmed passage releases sooner.
    if distance < -8.:
      return None
    if self.bump_memory.position is not None:
      from openpilot.selfdrive.kisapilot.bump_learning import offset
      stamp, lat, lon, heading = self.bump_memory.position
      lat, lon = offset(lat, lon, heading, max(0., v_ego)*(now-stamp))
      if self.bump_passage.matches(now, (*offset(lat, lon, heading, distance), heading)):
        return None
    return dict(target=self.autoNaviSpeedBumpSpeed, distance=distance)

  def _plus_bump_speed(self, now, v_ego, *, with_geometry=False):
    unavailable = (250., 0., 0.) if with_geometry else 250.
    if self.autoNaviSpeedCtrlMode < 2 or self.roadcate <= 1:
      return unavailable
    bump = self._live_plus_bump(now, v_ego)
    if bump is None:
      return unavailable
    target, distance = bump['target'], bump['distance']
    if (self.bump_display is not None and self.bump_display.get('source', 'navigation') == 'navigation' and
        abs(distance - self.bump_display['distance']) < 15):
      learned = self.bump_display['target']
      if math.isfinite(learned) and learned > 0:
        target = learned
        if self.bump_display.get('position_corrected'):
          distance = self.bump_display['distance']
    speed_cap = self.calculate_bump_speed(max(0., distance), target, v_ego*3.6, now, 'plus')
    return (speed_cap, distance, target) if with_geometry else speed_cap

  def _ui_bump_notice(self, now, v_ego):
    # Display the nearest notice; speed control separately compares all caps.
    candidates = []
    if self.bump_display is not None:
      target, distance = self.bump_display['target'], self.bump_display['distance']
      if math.isfinite(target) and target > 0 and math.isfinite(distance):
        candidates.append((target, max(0., distance)))
    bump = self._live_plus_bump(now, v_ego)
    if bump is not None and bump['distance'] > 0:
      same_bump = (self.bump_display is not None and self.bump_display.get('source', 'navigation') == 'navigation' and
                   abs(bump['distance'] - self.bump_display['distance']) < 15.)
      if not same_bump:
        candidates.append((bump['target'], bump['distance']))
    if getattr(self, 'xSpdType', -1) == 22 and self.xSpdDist > 0 and not getattr(self, '_nav_bump_passed', False):
      same_main_bump = self.bump_display is not None and abs(self.xSpdDist - self.bump_display['distance']) < 15
      if not same_main_bump:
        candidates.append((self.xSpdLimit, self.xSpdDist))
    if getattr(self, 'reviewed_notice', None) is not None:
      target, distance = self.reviewed_notice
      candidates = [(v, d) for v, d in candidates if v < target or abs(d-distance) > 22.]
      candidates.append((target, distance))
    if not candidates:
      return 0, 0
    target, distance = min(candidates, key=lambda item: item[1])
    return int(target), max(1, int(distance)) if distance > 0 else 0

  def _update_gps(self, v_ego, sm, gps_service):
    gps = sm[gps_service]
    #print(f"location = {sm.valid[llk]}, {sm.updated[llk]}, {sm.recv_frame[llk]}, {sm.recv_time[llk]}")
    if not sm.updated['carState'] or not sm.updated['carControl']: # or not sm.updated[llk]:
      return self.nPosAngle
    self.gps_valid = sm.updated[gps_service] and gps.hasFix

    now = time.monotonic()
    gps_updated_phone = (now - self.last_update_gps_time_phone) < 3
    gps_updated_navi = (now - self.last_update_gps_time_navi) < 3

    bearing = self.nPosAngle
    if gps_updated_navi:
      bearing = self.nPosAngle
    elif gps_updated_phone:
      bearing = self.nPosAnglePhone
    elif self.gps_valid:
      bearing = self.nPosAngle = gps.bearingDeg

    self.bearing_offset = 0.0


    #print(f"bearing = {bearing:.1f}, posA=={self.nPosAngle:.1f}, posP=={self.nPosAnglePhone:.1f}, offset={self.bearing_offset:.1f}, {gps_updated_phone}, {gps_updated_navi}")
    gpsDelayTimeAdjust = 0.0
    if gps_updated_navi:
      gpsDelayTimeAdjust = 0 #1.0

    external_gps_update_timedout = not (gps_updated_phone or gps_updated_navi)
    #print(f"gps_valid = {self.gps_valid}, bearing = {bearing:.1f}, pos = {location.positionGeodetic.value[0]:.6f}, {location.positionGeodetic.value[1]:.6f}")
    if self.gps_valid and external_gps_update_timedout:
      self.vpPosPointLatNavi = gps.latitude
      self.vpPosPointLonNavi = gps.longitude
      self.last_calculate_gps_time = now #sm.recv_time[llk]
    elif gps_updated_navi:
      if abs(self.bearing_measured - bearing) < 0.1:
          self.diff_angle_count += 1
      else:
          self.diff_angle_count = 0
      self.bearing_measured = bearing

      if self.diff_angle_count > 5:
        diff_angle = (self.nPosAngle - bearing) % 360
        if diff_angle > 180:
          diff_angle -= 360
        self.bearing_offset = self.bearing_offset * 0.9 + diff_angle * 0.1

    bearing_calculated = (bearing + self.bearing_offset) % 360

    dt = now - self.last_calculate_gps_time
    #print(f"dt = {dt:.1f}, {self.vpPosPointLatNavi}, {self.vpPosPointLonNavi}")
    if dt > 5.0:
      self.vpPosPointLat, self.vpPosPointLon = 0.0, 0.0
    elif dt == 0:
      self.vpPosPointLat, self.vpPosPointLon = self.vpPosPointLatNavi, self.vpPosPointLonNavi
    else:
      self.vpPosPointLat, self.vpPosPointLon = self.estimate_position(float(self.vpPosPointLatNavi), float(self.vpPosPointLonNavi), v_ego, bearing_calculated, dt + gpsDelayTimeAdjust)

    #self.debugText = " {} {:.1f},{:.1f}={:.1f}+{:.1f}".format(self.active_sdi_count, self.nPosAngle, bearing_calculated, bearing, self.bearing_offset)
    #print("nPosAngle = {:.1f},{:.1f} = {:.1f}+{:.1f}".format(self.nPosAngle, bearing_calculated, bearing, self.bearing_offset))

    return float(bearing_calculated)


  def estimate_position(self, lat, lon, speed, angle, dt):
    # KYD: Extrapolate the next fix from the last heading and speed.
    earth_radius_m = 6371000
    heading = math.radians(angle)
    distance_m = speed * dt
    north_m = distance_m * math.cos(heading)
    east_m = distance_m * math.sin(heading)
    return (
      lat + math.degrees(north_m / earth_radius_m),
      lon + math.degrees(east_m / (earth_radius_m * math.cos(math.radians(lat)))),
    )

  def _turn_progress_speed(self, sm, now, target):
    def fresh(service):
      return sm.valid[service] and 0. <= now-sm.recv_time[service] < .25
    services = ('carState', 'controlsState', 'modelV2', 'carControl')
    if not all(fresh(service) for service in services):
      self.turn_progress.reset()
      return target
    cs, model = sm['carState'], sm['modelV2']
    if len(model.orientationRate.z) != ModelConstants.IDX_N or len(model.velocity.x) != ModelConstants.IDX_N:
      self.turn_progress.reset()
      return target
    def preview(seconds):
      yaw = float(np.interp(seconds, ModelConstants.T_IDXS, model.orientationRate.z))
      speed = float(np.interp(seconds, ModelConstants.T_IDXS, model.velocity.x))
      return yaw/max(abs(speed), 3.)
    highway = self.navi_highway_stamp is not None and 0. <= now-self.navi_highway_stamp < 2.5
    extra = self.turn_progress.update(
      now=now, enabled=(self.autoTurnControl in (2, 3) and sm['carControl'].longActive and
                        not highway and not (cs.gasPressed or cs.brakePressed) and
                        0. <= now-self.tbt_blinker_stamp < 2.5),
      code=self.xTurnInfo, distance=self.xDistToTurn, speed=cs.vEgo,
      angle=cs.steeringAngleDeg, curvature=sm['controlsState'].curvature,
      preview=preview(1.), far_preview=preview(2.))
    if extra > 0.:
      self.debugText += f" turn45={math.degrees(self.turn_progress.heading):.0f}/{extra*3.6:.1f}"
    return target+extra*3.6 if target < 200. else target

  def update_auto_turn(self, v_ego_kph, sm, x_turn_info, x_dist_to_turn, check_steer=False):
    instruction = x_turn_info
    distance = x_dist_to_turn
    fork_window = np.interp(self.nRoadLimitSpeed, (30, 50, 100), (160, 200, 350))
    turn_window = np.interp(self.nTBTNextRoadWidth, (5, 10), (43, 60))
    approaching_turn = instruction in (1, 2, 5)
    approaching_fork = instruction in (3, 4, 6)
    side = "left" if instruction in (1, 3) else "right"

    if approaching_turn:
      # KYD: the second maneuver has its own direction, but no verified lane geometry yet.
      code = self.nTBTTurnType if check_steer else self.nTBTTurnTypeNext
      if instruction == 5:
        target = 20. * self.turn_speed_factor
      elif check_steer:
        now = time.monotonic()
        target = self.turn_speed.update(sm, now, code, distance, v_ego_kph/3.6, self.turn_speed_factor,
                                        self.nTBTNextRoadWidth, self.nRoadLimitSpeed,
                                        0. <= now-self.tbt_blinker_stamp < 2.5)
      else:
        target = turn_target(code, self.turn_speed_factor)
      trigger_distance = turn_window if instruction == 5 else fork_window
      label = "straight" if instruction == 5 else f"turn {side}"
    elif approaching_fork:
      target = self.nRoadLimitSpeed
      trigger_distance = fork_window
      label = "straight" if instruction == 6 else f"fork {side}"
    elif instruction in (7, 8):
      target, trigger_distance, label = 1, 1000, "straight"
    else:
      target, trigger_distance, label = 0, 1000, "none"

    if instruction in (1, 2, 5):
      # KYD: use a fixed approach margin so lowering the factor never raises the approach cap.
      reference = {1: 30., 2: 25., 5: 20.}[instruction]
      settle_distance = (self.autoTurnControlTurnEnd + 2.) * reference / 3.6
    elif approaching_fork:
      settle_distance = self.autoTurnControlTurnEnd * target / 3.6
    else:
      settle_distance = 5 if instruction in (7, 8) else 0

    ready = not distance > trigger_distance
    if not ready:
      label += " prepare"
    elif instruction in (1, 2) and distance > turn_window:
      label = f"atc {side}"

    if check_steer:
      self._track_turn_window(ready)
      # KYD: Keep the driver torque cancellation tied to the actual fork interval.
      if instruction in (3, 4) and 0 <= distance < trigger_distance:
        if not self.atc_paused:
          vehicle = sm["carState"]
          torque = vehicle.steeringTorque
          if vehicle.steeringPressed and (torque < 0 if instruction == 3 else torque > 0):
            self.atc_paused = True
      else:
        self.atc_paused = False
      if self.atc_paused:
        label += " canceled"

    cap = 250
    if target > 0 and distance > 0:
      cap = self.calculate_current_speed(distance - settle_distance, target, 0. if approaching_turn else 2.,
                                         self.autoNaviSpeedDecelRate)
    return cap, label, target, settle_distance

  def _track_turn_window(self, within_window):
    if within_window:
      self.atc_activate_count = max(0, self.atc_activate_count + 1)
    else:
      self.atc_activate_count = min(0, self.atc_activate_count - 1)
    if self.autoTurnMapChange > 0:
      display_mode = {2: "MAP", -50: "ROAD"}.get(self.atc_activate_count)
      if display_mode is not None:
        self.command_index += 100
        self.command_name, self.command_argument = "DISPLAY", display_mode

  def update_kisa(self, payload):
    self.active_kisa_count = 100
    speed_key = "kisawazeroadspdlimit"
    if speed_key in payload and payload[speed_key] > 0:
      limit = payload[speed_key]
      print(f"{speed_key}: {limit} km/h")
      limit = limit if self.is_metric else limit * CV.MPH_TO_KPH
      self.nRoadLimitSpeed = self.road_limit_raw = limit
      self.road_limit_stamp = time.monotonic()

    road_key = "kisawazeroadname"
    if road_key in payload:
      road = payload[road_key]
      print(f"{road_key}: {road}")
      self.szPosRoadName = road

    report_key, distance_key = "kisawazereportid", "kisawazealertdist"
    if report_key not in payload or distance_key not in payload:
      return
    report = payload[report_key]
    match = re.search(r"(\d+)", payload[distance_key].lower())
    metres = int(match[1]) if match else 0
    if not self.is_metric:
      metres = int(metres * .3048)
    print(f"{report}: {metres} m")
    for keyword, category in (("camera", 101), ("police", 100)):
      if keyword in report:
        unit_scale = 1 if self.is_metric else CV.MPH_TO_KPH
        self.xSpdLimit = self.nRoadLimitSpeed + 5 * unit_scale
        self.xSpdDist, self.xSpdType = metres, category
        break

  def _update_signal_display(self, sm, gps_service, CS, now):
    # Latch sparse bookmark events even on ticks skipped by the 5 Hz learner.
    if sm.updated['userBookmark'] and sm.valid['userBookmark']:
      self.manual_bookmark_time=sm.logMonoTime['userBookmark']*1e-9
    if now-self.signal_update_time < .2:
      return
    self.signal_update_time = now
    if CS is None or not sm.valid['carState'] or not sm.alive['carState']:
      self.signal_display = blank_signal()
      return
    try:
      raw = self.signal_params.get('NavigationSignalSnapshot')
      signal = json.loads(raw).get('directional', {}) if raw else {}
    except (ValueError, TypeError, AttributeError):
      signal = {}
    gps = sm[gps_service]
    position = dict(valid=bool(sm.valid[gps_service] and sm.alive[gps_service] and gps.hasFix),
                    age=now-sm.recv_time[gps_service], lat=gps.latitude, lon=gps.longitude,
                    bearing=gps.bearingDeg, accuracy=gps.horizontalAccuracy, stamp=sm.logMonoTime[gps_service]*1e-9)
    navigation = dict(age=now-self.last_update_gps_time_navi, lat=self.vpPosPointLatNavi,
                      lon=self.vpPosPointLonNavi, speed=self.nPosSpeed, bearing=self.nPosAngle, turn=self.nTBTTurnType,
                      turn_distance=self.nTBTDist, lane_points=self.signal_lane_points)
    self.signal_memory.learn = bool(self.params.get('SignalLearningEnabled', return_default=True)) and not PC and 'REPLAY' not in os.environ
    lead = sm['radarState'].leadOne
    lead_start = bool(sm.valid['radarState'] and sm.alive['radarState'] and lead.present and lead.vLead > 1)
    lead_present = bool(sm.valid['radarState'] and sm.alive['radarState'] and lead.present and lead.dRel < 80)
    model_hint = (sm['longitudinalPlan'].trafficState if sm.valid['longitudinalPlan'] and
                  sm.alive['longitudinalPlan'] and 0<=now-sm.recv_time['longitudinalPlan']<.5 else 0)
    self.signal_display = self.signal_memory.update(signal, now, time.time(), position, navigation,
                                                    self.signal_vision, CS.vEgo, lead_start,
                                                    left_blinker=CS.leftBlinker, right_blinker=CS.rightBlinker,
                                                    steering_angle=CS.steeringAngleDeg,
                                                    model_hint=model_hint, lead_present=lead_present)
    radar_fresh=(sm.valid['radarState'] and sm.alive['radarState'] and
                 0<=now-sm.recv_time['radarState']<.3)
    no_lead=radar_fresh and not (sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present)
    display=self.signal_display
    movement='left' if CS.leftBlinker and not CS.rightBlinker else 'straight'
    if CS.rightBlinker:movement='right'
    state=display.get('leftState' if movement=='left' else 'straightState',0)
    red=(state==1 if display.get('source') in ('TMAP','VISION') and state else model_hint==1)
    heading=self.signal_memory.heading
    enabled=self.signal_memory.learn and sm.valid['carState'] and sm.alive['carState']
    mark=self.manual_bookmark_time
    saved=self.manual_stop_lines.observe(
      now,time.time(),position,CS.vEgo,heading if heading is not None else gps.bearingDeg,movement,
      red,no_lead,CS.brakePressed,CS.gasPressed,CS.steeringAngleDeg,str(CS.gearShifter)=='drive',
      bookmark_stamp=mark,enabled=enabled,
      trusted_green=display.get('source') in ('TMAP','VISION') and state==GREEN)
    if saved:
      self.params.put('SavedStopLines',self.manual_stop_lines.export())
      self.manual_stop_lines.dirty=False
      cloudlog.event('manual_stop_line_saved',points=len(self.manual_stop_lines.points),movement=movement)
    target=self.manual_stop_lines.target(now,time.time(),position,CS.vEgo,
      heading if heading is not None else gps.bearingDeg,movement,red,no_lead,
      enabled=enabled and str(CS.gearShifter)=='drive')
    self.signal_params.put('ManualStopLineTarget',json.dumps(target or {}))
    if bool(target)!=self.manual_target_active:
      cloudlog.event('manual_stop_line_target',active=bool(target),target=target or {})
      self.manual_target_active=bool(target)
    if self.signal_memory.dirty and now-self.signal_save_time > 60:
      self.params.put('LearnedSignalCycles', self.signal_memory.export())
      self.signal_memory.dirty = False
      self.signal_save_time = now

  def _curve_speed_lower_limit(self, CS, vturn_speed):
    # A general curve floor must not turn a slow tight corner into a 40 km/h target.
    valid = (CS is not None and math.isfinite(CS.vEgo) and math.isfinite(CS.steeringAngleDeg) and
             math.isfinite(vturn_speed) and 1.0 <= CS.vEgo <= 12.0)
    if not valid:
      self.sharp_turn_speed_active = False
    elif self.sharp_turn_speed_active:
      self.sharp_turn_speed_active = abs(CS.steeringAngleDeg) >= 30. and 8. <= abs(vturn_speed) <= 40.
    else:
      self.sharp_turn_speed_active = abs(CS.steeringAngleDeg) >= 60. and 8. <= abs(vturn_speed) <= 35.
    return min(self.autoCurveSpeedLowerLimit, 15.) if self.sharp_turn_speed_active else self.autoCurveSpeedLowerLimit

  def _advance_guidance(self, travelled_m):
    # KYD: Age the three feed timers once per publish and advance the existing distance counters.
    self.xSpdDist = max(self.xSpdDist - travelled_m, -1000)
    self.xDistToTurn -= travelled_m
    self.xDistToTurnNext -= travelled_m
    self.active_count = max(self.active_count - 1, 0)
    self.active_sdi_count = max(self.active_sdi_count - 1, 0)
    self.active_kisa_count = max(self.active_kisa_count - 1, 0)
    if self.active_kisa_count > 0 or (self.active_count > 0 and self.active_sdi_count > 0):
      self.guidance_level = 2
    else:
      self.guidance_level = int(self.active_count > 0)

  def _update_countdown(self, speed_mps, speed_kph, source, bump_passed):
    # KYD: Keep turn and enforcement countdowns independent before choosing the audio cue.
    def seconds_left(distance, previous):
      return min(previous, int(max(distance - speed_mps, 1) / max(1, speed_mps) + .5))

    camera_seconds = turn_seconds = 100
    if self.autoNaviCountDownMode > 0:
      skip_bump = self.xSpdType == 22 and self.autoNaviCountDownMode == 1
      if not skip_bump and self.xSpdDist > 0 and not bump_passed:
        camera_seconds = seconds_left(self.xSpdDist, self.left_spd_sec)
      if self.xDistToTurn > 0:
        turn_seconds = seconds_left(self.xDistToTurn, self.left_tbt_sec)
    self.left_spd_sec, self.left_tbt_sec = camera_seconds, turn_seconds

    next_second = min(camera_seconds, turn_seconds)
    if next_second > 11:
      self.left_sec = self.max_left_sec = 100
    else:
      self.sdi_inform = source in ("cam", "hda")
      self.max_left_sec = min(11, max(6, int(speed_kph / 10) + 1))
    if next_second != self.left_sec:
      starts_notice = next_second == self.max_left_sec and self.sdi_inform
      continues_notice = 1 <= next_second < self.max_left_sec or (next_second, self.left_sec) == (0, 1)
      if starts_notice:
        self.distance_countdown_seconds = 11
      elif continues_notice:
        self.distance_countdown_seconds = next_second
      self.left_sec = next_second
    return camera_seconds, turn_seconds

  def _write_section_average(self, nav, now):
    # KYD: Invalidate the app average on source changes, data loss and section exit.
    sample = self.section_average
    average = fresh_section_average(sample, now)
    nav.sectionAverageValid = (average is not None and sample.source == nav.naviSource and self.guidance_level > 1 and
                               self.xSpdType == 4 and self.xSpdDist > 0 and sample.limit == self.xSpdLimit_org and
                               (sample.limit, sample.distance) == (self.section_speed_limit, self.section_distance))
    nav.sectionAverageKph = average if nav.sectionAverageValid else 0.

  def _write_section(self, nav, sm, now, candidates):
    # KYD: Match the active section, including the secondary TMAP slot.
    eligible = (self.is_metric and nav.sectionAverageValid and nav.naviSource in ("naver-map", "tmap") and
                nav.desiredSource == "section" and nav.xSpdType == 4 and nav.desiredSpeed >= nav.xSpdLimitOrg and
                self.section_speed_limit == nav.xSpdLimitOrg and self.autoNaviSpeedSafetyFactor >= 1.)
    ready = eligible and all(sm.valid[k] and sm.alive[k] and 0. <= now - sm.recv_time[k] < .3
                             for k in ("carState", "carControl", "radarState"))
    if ready:
      cs, control = sm["carState"], sm["carControl"]
      ready = (cs.canValid and control.enabled and control.longActive and cs.cruiseState.enabled and
               5. <= cs.vEgo <= 38. and not cs.brakePressed and not cs.gasPressed)
    preview, reason = section_preview(nav, sm, now, candidates, self.section_camera, section_active=ready)
    nav.sectionKph = preview
    nav.sectionReason = "WAIT" if eligible and not ready and preview > 0 else reason
    nav.sectionSpeedActive = bool(ready and preview >= nav.xSpdLimitOrg > 0)
    if nav.sectionSpeedActive:
      nav.desiredSpeed = int(preview)

  def _apply_speed_overrides(self, desired_speed, source, sdi_speed, sdi_source):
    # KYD: Stored pedal and RES targets must respect the active camera, section or bump.
    if self.gas_override_speed > desired_speed:
      desired_speed, source = self.gas_override_speed, "gas"
    elif source == "road" and self.desired_speed_vcruise > desired_speed:
      desired_speed, source = self.desired_speed_vcruise, "road++"
    if sdi_speed < desired_speed:
      return sdi_speed, sdi_source
    return desired_speed, source

  def update_navi(self, remote_ip, sm, pm, vturn_speed, gps_service):

    limit_speed = 200
    self.debugText = ""
    self.update_params()
    if sm.alive['carState'] and sm.alive['selfdriveState']:
      CS = sm['carState']
      v_ego = CS.vEgo
      v_ego_kph = v_ego * CV.MS_TO_KPH
      distanceTraveled = sm['selfdriveState'].distanceTraveled
      delta_dist = distanceTraveled - self.totalDistance
      self.totalDistance = distanceTraveled
      if CS.roadLimitSpeed > 0 and self.guidance_level <= 1:
        self.nRoadLimitSpeed = CS.roadLimitSpeed
        self.road_limit_raw = CS.roadLimitSpeed
        self.road_limit_stamp = (time.monotonic() if CS.canValid and
                                 sm.all_checks(['carState']) and
                                 0 <= time.monotonic()-sm.recv_time['carState'] < .2 else None)
        limit_speed = self._road_limit_with_offset()
    else:
      v_ego = v_ego_kph = 0
      delta_dist = 0
      CS = None

    road_speed_limit_changed = True if self.nRoadLimitSpeed != self.nRoadLimitSpeed_last else False
    self.nRoadLimitSpeed_last = self.nRoadLimitSpeed
    #self.bearing = self.nPosAngle #self._update_gps(v_ego, sm)
    self.bearing = self._update_gps(v_ego, sm, gps_service)

    self._advance_guidance(delta_dist)

    if self.autoRoadSpeedLimitOffset >= 0 and self.guidance_level>=2:
      if self.nRoadLimitSpeed >= 30:
        limit_speed = self._road_limit_with_offset()

    if self.guidance_level <= 1:
      self._clear_inactive_guidance()
    self._expire_nav_guidance()

    bump_now = time.monotonic()
    self._update_signal_display(sm, gps_service, CS, bump_now)
    self._bump_cruise_speed = CS.vCruise if CS is not None and sm.valid['carState'] else None
    learning_enabled = self.params.get("BumpLearningEnabled", return_default=True)
    if CS is not None and sm.valid['carState']:
      gps = sm[gps_service]
      if (sm.valid[gps_service] and sm.alive[gps_service] and gps.hasFix and
          math.isfinite(gps.bearingAccuracyDeg) and 0 <= gps.bearingAccuracyDeg <= 20):
        self.bump_memory.gps(sm.recv_time[gps_service], gps.latitude, gps.longitude,
                             gps.bearingDeg, gps.horizontalAccuracy)
      else:
        self.bump_memory.position = None
    else:
      self.bump_memory.position = None
    plus_bump = self._live_plus_bump(bump_now, v_ego)
    plus_distance = (plus_bump['distance'] if plus_bump is not None and
                     self.autoNaviSpeedCtrlMode >= 2 and self.roadcate > 1 else None)
    if learning_enabled and CS is not None and sm.valid['carState']:
      # Keep learning telemetry available during a pedal override. This is
      # separate from the stricter front-lift release gate below.
      control = sm['carControl']
      stamp = sm.logMonoTime['carControl'] * 1e-9
      if (sm.valid['carControl'] and sm.alive['carControl'] and 0 <= bump_now-stamp < .2 and
          len(control.angularVelocity) == 3):
        self.bump_memory.pitch_sample(stamp, float(control.angularVelocity[1]))
      self.bump_memory.base = self.autoNaviSpeedBumpSpeed
      self.bump_memory.raise_limit = float(self.params.get("BumpLearningMaxIncreaseKph", return_default=True) or 0)
      button_changed = CS.cruiseButtons != self.bump_button_last and CS.cruiseButtons != 0
      self.bump_button_last = CS.cruiseButtons
      manual = not sm['carControl'].longActive or CS.brakePressed or CS.gasPressed or button_changed
      lead = sm['radarState'].leadOne
      following = lead.present and lead.dRel < max(30, v_ego * 4)
      eligible = (sm.valid['carControl'] and sm.alive['carControl'] and
                  sm.valid['radarState'] and sm.alive['radarState'] and not following and
                  sm['carControl'].longActive and not manual)
      nav_bump = self.xSpdDist if self.xSpdType == 22 and self.guidance_level > 1 else plus_distance
      # KYD: Separate deliberate pedal feedback from following, turns and enforcement.
      pedal_context = (sm.valid['carControl'] and sm.alive['carControl'] and
                           0 <= bump_now-sm.recv_time['carControl'] < .2 and
                           sm.valid['radarState'] and sm.alive['radarState'] and
                           0 <= bump_now-sm.recv_time['radarState'] < .5 and not following and
                           not button_changed and abs(CS.steeringAngleDeg) < 30 and
                           not (self.xTurnInfo >= 0 and -10 < self.xDistToTurn < 80) and
                           not (self.xSpdType not in [-1, 22] and 0 < self.xSpdDist < 150))
      override_eligible = (pedal_context and sm['carControl'].enabled and not CS.brakePressed and
                           self.nRoadLimitSpeed > 0)
      self.bump_display = self.bump_memory.tick(bump_now, v_ego_kph, nav_bump, manual, eligible,
                                               CS.gasPressed, override_eligible, CS.brakePressed,
                                               self.nRoadLimitSpeed, self.bump_passage.candidate is not None,
                                               brake_learning_eligible=pedal_context)
      for event in self.bump_memory.override_events:
        cloudlog.event('bump_pedal_override_learning', **event)
      self.bump_memory.override_events.clear()
      if self.bump_memory.dirty and bump_now - self.bump_save_time > 5:
        self.params.put("LearnedBumpLocations", self.bump_memory.export())
        self.bump_memory.dirty = False
        self.bump_save_time = bump_now
    else:
      self.bump_memory.pending = None
      self.bump_display = None
    nav_distance = self.xSpdDist if self.xSpdType == 22 and self.guidance_level > 1 else None
    # The receiver can publish a new packet during bump-memory processing.
    # Sample the clock after reading its stamp so that a fresh packet cannot
    # look future-dated and reset a confirmed crossing inside 35 m.
    packet = self.navigation_packet_stamp
    reviewed_now = time.monotonic()
    self.reviewed_notice = self.reviewed_site.update(
      reviewed_now, self.bump_memory.position, gps.horizontalAccuracy if self.bump_memory.position else 0.,
      v_ego, nav_distance if nav_distance is not None else plus_distance, self.autoNaviSpeedBumpSpeed,
      enabled=(learning_enabled and self.autoNaviSpeedCtrlMode >= 2 and self.roadcate > 1 and
               self.guidance_level > 1 and getattr(self, 'navi_source', '') in ('tmap', 'naver-map') and
               packet is not None and 0. <= reviewed_now-packet < 3. and CS is not None and CS.canValid))
    # Record source changes once per encounter, without logging every frame.
    memory_key = None
    if self.bump_display is not None:
      notice = self.bump_display
      memory_key = (notice.get('source','unknown'),round(notice.get('record_lat',0.),6),
                    round(notice.get('record_lon',0.),6),int(notice['target']),
                    notice.get('physical_passes',0),notice.get('clear_passes',0))
      if memory_key != getattr(self,'_bump_memory_log_key',None):
        cloudlog.event('bump_memory_target', **notice)
    elif getattr(self,'_bump_memory_log_key',None) is not None:
      cloudlog.event('bump_memory_release', reason='no_eligible_local_target')
    self._bump_memory_log_key = memory_key

    # A secondary bump can drive passage detection without replacing the main
    # camera's nav_distance/nav_bump_passed state.
    map_passage_distance = nav_distance if nav_distance is not None else plus_distance
    passage_distance = map_passage_distance
    if self.bump_display is not None:
      learned_distance = self.bump_display['distance']
      matching = self.bump_display.get('source') == 'navigation' and self.bump_display.get('position_corrected')
      if passage_distance is None or (matching and abs(passage_distance - learned_distance) < 15):
        passage_distance = learned_distance
    pitch = None
    control = sm['carControl']
    if (CS is not None and sm.valid['carControl'] and sm.alive['carControl'] and
        0 <= bump_now-sm.recv_time['carControl'] < .2 and control.longActive and
        not (CS.gasPressed or CS.brakePressed) and
        len(control.orientationNED) == 3 and len(control.angularVelocity) == 3):
      pitch = (sm.logMonoTime['carControl']*1e-9, float(control.orientationNED[1]),
               float(control.angularVelocity[1]), float(CS.aEgo))
    self.bump_passage.update(bump_now, v_ego_kph, passage_distance, self.bump_memory.position,
                             self.bump_memory.samples, self.bump_memory.sensor_last,
                             enabled=CS is not None and sm.valid['carState'] and abs(CS.steeringAngleDeg) < 30.,
                             pitch=pitch, map_distance=map_passage_distance)
    if self.bump_passage.release_event is not None:
      cloudlog.event('bump_front_release', **self.bump_passage.release_event)
    nav_bump_passed = False
    if self.bump_memory.position is not None:
      stamp, lat, lon, heading = self.bump_memory.position
      from openpilot.selfdrive.kisapilot.bump_learning import offset
      lat, lon = offset(lat, lon, heading, max(0., v_ego)*(bump_now-stamp))
      if nav_distance is not None:
        nav_bump_passed = self.bump_passage.matches(bump_now, (*offset(lat, lon, heading, nav_distance), heading))
      if self.bump_display is not None and self.bump_passage.matches(
          bump_now, (*offset(lat, lon, heading, self.bump_display['distance']), heading)):
        self.bump_display = None
    if self.bump_passage.event is not None:
      corrected = self.bump_memory.observe_passage(
        self.bump_passage.event, position_accurate=gps.horizontalAccuracy <= 3.) if learning_enabled else False
      cloudlog.event('bump_sensor_passed', **self.bump_passage.event, position_corrected=corrected)
    learned_bump_speed = 250
    if self.bump_display is not None and self.autoNaviSpeedCtrlMode >= 2:
      # Keep the cap until the car is beyond the recorded location; do not release at d=0.
      learned_bump_speed = self.calculate_bump_speed(max(0, self.bump_display['distance']),
                                                     self.bump_display['target'], v_ego_kph, bump_now, 'learned')

    sdi_speed = 250
    bump_control_distance = bump_control_target = 0.
    hda_active = False

    if (self.xSpdDist > 0 or self.xSpdType in [100, 101]) and self.guidance_level > 0 and not nav_bump_passed:
      if self.xSpdType == 22 and self.bump_display is not None and abs(self.xSpdDist-self.bump_display['distance']) < 15:
        self.xSpdLimit = self.bump_display['target']
      if self.xSpdType == 22:
        approach_distance = self.xSpdDist
        if (self.bump_display is not None and self.bump_display.get('source') == 'navigation' and
            self.bump_display.get('position_corrected') and
            abs(approach_distance - self.bump_display['distance']) < 15):
          approach_distance = self.bump_display['distance']
        sdi_speed = min(sdi_speed, self.calculate_bump_speed(
          max(0., approach_distance), self.xSpdLimit, v_ego_kph, bump_now, 'main'))
        bump_control_distance, bump_control_target = approach_distance, self.xSpdLimit
      else:
        sdi_speed = min(sdi_speed, self.calculate_current_speed(
          self.xSpdDist, self.xSpdLimit, self.autoNaviSpeedCtrlEnd, self.autoNaviSpeedDecelRate))
      self.guidance_level = 5 if self.xSpdType == 22 else 3
      if self.xSpdType == 4 or (self.xSpdType in [100, 101] and self.xSpdDist <= 0):
        sdi_speed = self.xSpdLimit
        self.guidance_level = 4
    elif CS is not None and CS.speedLimit > 0 and CS.speedLimitDistance > 0:
      sdi_speed = min(sdi_speed,
                      self.calculate_current_speed(CS.speedLimitDistance,
                                                   CS.speedLimit * self.autoNaviSpeedSafetyFactor,
                                                   self.autoNaviSpeedCtrlEnd,
                                                   self.autoNaviSpeedDecelRate))
      #self.guidance_level = 6
      hda_active = True

    #print(f"sdi_speed: {sdi_speed}, hda_active: {hda_active}, xSpdType: {self.xSpdType}, xSpdDist: {self.xSpdDist}, guidance_level: {self.guidance_level}, v_ego_kph: {v_ego_kph}, nRoadLimitSpeed: {self.nRoadLimitSpeed}")
    # Keep the section cap while a nearer, lower camera target uses its normal
    # distance-based braking curve. Do not accelerate above the section target.
    if self.guidance_level > 1 and getattr(self, "section_speed_limit", 0) > 0:
      sdi_speed = min(sdi_speed, self.section_speed_limit * self.autoNaviSpeedSafetyFactor)


    atc_desired, self.atcType, self.atcSpeed, self.atcDist = self.update_auto_turn(v_ego*3.6, sm, self.xTurnInfo, self.xDistToTurn, True)
    atc_desired_next, _, _, _ = self.update_auto_turn(v_ego*3.6, sm, self.xTurnInfoNext, self.xDistToTurnNext, False)
    # Relax only this maneuver's TBT cap. The next turn, camera, bump, route,
    # model-curve and road caps are still selected independently below.
    atc_desired = self._turn_progress_speed(sm, bump_now, atc_desired)

    if self.nSdiType  >= 0: # or self.guidance_level > 0:
      pass
      # self.debugText = (
      #   f"Atc:{atc_desired:.1f}," +
      #   f"{self.xTurnInfo}:{self.xDistToTurn:.1f}, " +
      #   f"I({self.nTBTNextRoadWidth},{self.roadcate}) " +
      #   f"Atc2:{atc_desired_next:.1f}," +
      #   f"{self.xTurnInfoNext},{self.xDistToTurnNext:.1f}"
      # )
      #self.debugText = "" #f" {self.nSdiType}/{self.nSdiSpeedLimit}/{self.nSdiDist},BLOCK:{self.nSdiBlockType}/{self.nSdiBlockSpeed}/{self.nSdiBlockDist}, PLUS:{self.nSdiPlusType}/{self.nSdiPlusSpeedLimit}/{self.nSdiPlusDist}"
    #elif self.nGoPosDist > 0 and self.guidance_level > 1:

    else:
      #self.debugText = ""
      pass

    if self.autoTurnControl not in [2, 3]:    # auto turn speed control
      atc_desired = atc_desired_next = 250

    if self.autoTurnControl not in [1,2]:    # auto turn control
      self.atcType = "none"


    sdi_source = "hda" if hda_active else "bump" if self.xSpdType == 22 else "section" if self.xSpdType == 4 else "police" if self.xSpdType == 100 else "waze" if self.xSpdType == 101 else "cam"
    # Re-evaluate after passage detection so a just-crossed bump releases in this cycle.
    plus_bump_speed, plus_distance, plus_target = self._plus_bump_speed(bump_now, v_ego, with_geometry=True)
    if plus_bump_speed < sdi_speed:
      sdi_speed, sdi_source = plus_bump_speed, "bump"
      bump_control_distance, bump_control_target = plus_distance, plus_target
    if learned_bump_speed < sdi_speed:
      sdi_speed, sdi_source = learned_bump_speed, "bump"
      bump_control_distance = self.bump_display['distance']
      bump_control_target = self.bump_display['target']
    # A reviewed site competes independently with the raw map and memory.
    # Never replace a lower cap or change a following marker's distance.
    if getattr(self, 'reviewed_notice', None) is not None:
      target, distance = self.reviewed_notice
      reviewed_speed = self.calculate_bump_speed(distance, target, v_ego_kph, bump_now, 'reviewed')
      if reviewed_speed < sdi_speed:
        sdi_speed, sdi_source = reviewed_speed, "bump"
        bump_control_distance, bump_control_target = distance, target
    speed_n_sources = [
      (atc_desired, "atc"),
      (atc_desired_next, "atc2"),
      (sdi_speed, sdi_source),
      (limit_speed, "road"),
    ]
    curve_lower_limit = self._curve_speed_lower_limit(CS, vturn_speed)
    if self.turnSpeedControlMode in [1,2]:
      speed_n_sources.append((max(abs(vturn_speed), curve_lower_limit), "vturn"))

    model_turn_speed = max(sm['modelV2'].meta.modelTurnSpeed, self.autoCurveSpeedLowerLimit)
    if model_turn_speed < 200 and abs(vturn_speed) < 120:
      speed_n_sources.append((model_turn_speed, "model"))

    desired_speed, source = min(speed_n_sources, key=lambda x: x[0])

    # Clear overrides even when carState is temporarily unavailable. Otherwise
    # the one-cycle road-change event can be consumed without clearing memory.
    if road_speed_limit_changed:
      self.gas_override_speed = 0
      self.desired_speed_vcruise = 0
      self.desired_speed_vcruise_prev = 0
      self.res_speed_override = False
      self.cruise_button_last = Buttons.RES_ACCEL

    if CS is not None:
      if source != self.source_last:
        self.gas_override_speed = 0
        self.gas_pressed_state = CS.gasPressed
        if self.desired_speed_vcruise != 0:
          self.desired_speed_vcruise_prev = self.desired_speed_vcruise
          self.desired_speed_vcruise = 0
      if road_speed_limit_changed or CS.brakePressed or not CS.cruiseState.enabled:
        self.gas_override_speed = 0
        self.desired_speed_vcruise = 0
        self.desired_speed_vcruise_prev = 0
        self.res_speed_override = False
      elif CS.gasPressed and not self.gas_pressed_state and self.autoGasSync:
        #self.gas_override_speed = max(v_ego_kph, self.gas_override_speed)
        self.gas_override_speed = max(CS.vEgoCluster*CV.MS_TO_KPH, self.gas_override_speed)
      elif CS.cruiseButtons == Buttons.SET_DECEL:
        if self.gas_override_speed != 0:
          self.gas_override_speed = 0
        if self.desired_speed_vcruise != 0:
          self.desired_speed_vcruise = 0
        self.desired_speed_vcruise_prev = 0
        self.res_speed_override = False
      elif CS.cruiseButtons == Buttons.RES_ACCEL and self.cruise_button_last != Buttons.RES_ACCEL:
        # cruise.py owns the RES increment; do not add the offset twice here.
        self.desired_speed_vcruise = CS.vCruiseCluster
        self.res_speed_override = True
        self.gas_override_speed = 0
      elif CS.gasTok:
        self.res_speed_override = False
        self.desired_speed_vcruise = CS.vCruiseCluster + self.autoRoadSpeedLimitOffset
        if self.desired_speed_vcruise <= desired_speed:
          self.desired_speed_vcruise = desired_speed + self.autoRoadSpeedLimitOffset
        self.gas_override_speed = 0
      else:
        self.gas_pressed_state = False
      self.source_last = source
      self.cruise_button_last = CS.cruiseButtons

      if self.desired_speed_vcruise != 0 and desired_speed < self.desired_speed_vcruise and source in ["cam", "section", "police", "bump", "hda"]:
        self.desired_speed_vcruise_prev = self.desired_speed_vcruise
        self.desired_speed_vcruise = 0
      elif self.desired_speed_vcruise_prev != 0 and not road_speed_limit_changed and source == "road":
        self.desired_speed_vcruise = self.desired_speed_vcruise_prev
        self.desired_speed_vcruise_prev = 0

      # Button and cruise updates arrive independently; track the final setting.
      if self.res_speed_override and self.desired_speed_vcruise != 0:
        self.desired_speed_vcruise = CS.vCruiseCluster

      desired_speed, source = self._apply_speed_overrides(desired_speed, source, sdi_speed, sdi_source)

    left_spd_sec, left_tbt_sec = self._update_countdown(v_ego, v_ego_kph, source, nav_bump_passed)

    tbt_now = time.monotonic()
    # This subscriber polls at 10 Hz; check sample validity and age directly.
    def tbt_fresh(service):
      return sm.valid[service] and 0 <= tbt_now - sm.recv_time[service] < .25

    lane_width = 0.
    if tbt_fresh('lateralPlan'):
      lateral_plan = sm['lateralPlan']
      if min(lateral_plan.lProb, lateral_plan.rProb) >= .5:
        lane_width = lateral_plan.laneWidth

    try:
      self.tbt_blinker.update(tbt_now, self.nTBTTurnType, self.xDistToTurn,
                              tbt_now-self.tbt_blinker_stamp, CS,
                              self.params.get_bool("NavTurnSignalExperiment") and
                              tbt_fresh('carState') and tbt_fresh('selfdriveState'),
                              position_ready=self.tbt_blinker.position_ready(tbt_now, sm, gps_service, self.tbt_blinker_stamp),
                              next_road_width=self.nTBTNextRoadWidth, lane_width=lane_width,
                              lane_count=self.turn_speed.lanes, car_sample_time=sm.recv_time["carState"])
    except OSError:
      # Existing requests expire if IPC cannot be refreshed.
      pass
    self._update_cmd()
    msg = messaging.new_message('kisaNavigation')
    msg.valid = True
    msg.kisaNavigation.guidanceLevel = self.guidance_level
    navigation_stamp = getattr(self, 'navigation_packet_stamp', None)
    msg.kisaNavigation.naviConnected = navigation_stamp is not None and 0. <= time.monotonic()-navigation_stamp < 3.
    msg.kisaNavigation.leftLaneRestricted = msg.kisaNavigation.naviConnected and getattr(self, 'left_restricted', False)
    msg.kisaNavigation.naviSource = getattr(self, "navi_source", "") if msg.kisaNavigation.naviConnected else ""
    self._write_section_average(msg.kisaNavigation, tbt_now)
    msg.kisaNavigation.nRoadLimitSpeed = int(self.nRoadLimitSpeed)
    msg.kisaNavigation.roadLimitSpeedRaw = int(self.road_limit_raw)
    limit_stamp = self.road_limit_stamp
    msg.kisaNavigation.roadLimitSpeedValid = bool(limit_stamp is not None and
                                           0 <= tbt_now-limit_stamp < 2.5 and 0 < self.road_limit_raw <= 140)
    highway_stamp = self.navi_highway_stamp
    msg.kisaNavigation.naviHighway = highway_stamp is not None and 0 <= tbt_now - highway_stamp < 2.5
    msg.kisaNavigation.remote = remote_ip
    msg.kisaNavigation.xSpdType = -1 if nav_bump_passed else int(self.xSpdType)
    msg.kisaNavigation.xSpdLimit = 0 if nav_bump_passed else int(self.xSpdLimit)
    # KYD: The HUD selects road notices from the numeric type, speed and distance.
    msg.kisaNavigation.xSpdLimitOrg = 0 if nav_bump_passed else int(self.xSpdLimit_org)
    msg.kisaNavigation.xSpdDist = 0 if nav_bump_passed else int(self.xSpdDist)
    msg.kisaNavigation.xSpdCountDown = int(left_spd_sec)
    msg.kisaNavigation.xTurnInfo = int(self.xTurnInfo)
    msg.kisaNavigation.xDistToTurn = int(self.xDistToTurn)
    msg.kisaNavigation.xTurnCountDown = int(left_tbt_sec)
    msg.kisaNavigation.atcType = self.atcType
    msg.kisaNavigation.vTurnSpeed = int(vturn_speed)
    msg.kisaNavigation.szPosRoadName = self.szPosRoadName + self.debugText
    msg.kisaNavigation.szTBTMainText = self.szTBTMainText
    msg.kisaNavigation.desiredSpeed = int(desired_speed)
    # Keep the continuous approach ceiling separate from the integer HUD speed.
    msg.kisaNavigation.bumpSpeedCap = float(desired_speed) if source == "bump" else 0.0
    # KYD: braking geometry belongs to the cap winner, regardless of the HUD notice.
    if source == "bump":
      msg.kisaNavigation.bumpControlDistance = float(bump_control_distance)
      msg.kisaNavigation.bumpControlTarget = float(bump_control_target)
    msg.kisaNavigation.desiredSource = source
    self._write_section(msg.kisaNavigation, sm, tbt_now, speed_n_sources)
    self._write_companion_state(msg.kisaNavigation, v_ego_kph)

    msg.kisaNavigation.nGoPosDist = self.nGoPosDist
    msg.kisaNavigation.nGoPosTime = self.nGoPosTime

    coords_str = ""
    # KYD: the phone route is independent of the HUD and the background map.
    preview = self.route_preview
    if preview is not None and msg.kisaNavigation.naviSource in ("naver-map", "tmap"):
      coords_str = preview.project(self.vpPosPointLon, self.vpPosPointLat, self.bearing)
      if self.route_preview is not preview:
        coords_str = ""
      elif coords_str:
        msg.kisaNavigation.previewLongitude, msg.kisaNavigation.previewLatitude = preview.origin
        target = route_target(sm, msg.kisaNavigation, preview, time.monotonic(), self.curve_fix_stamp,
                              self.turnSpeedControlMode, self.mapTurnSpeedFactor, self.autoCurveSpeedLowerLimit,
                              self.autoNaviSpeedDecelRate)
        if self.route_preview is preview:
          msg.kisaNavigation.routeCurveSpeed = target
    msg.kisaNavigation.naviPaths = coords_str

    self._nav_bump_passed = nav_bump_passed
    ui_bump_target, ui_bump_distance = self._ui_bump_notice(bump_now, v_ego)
    msg.kisaNavigation.bumpTarget = ui_bump_target
    msg.kisaNavigation.bumpDistance = ui_bump_distance
    msg.kisaNavigation.bumpLearningText = (self.bump_memory.notice if learning_enabled and
                                    bump_now < self.bump_memory.notice_until else "")
    msg.kisaNavigation.bumpSoundSequence = self.bump_memory.sound_seq if learning_enabled else 0
    msg.kisaNavigation.bumpSoundEnabled = bool(self.params.get("LearnedBumpAudioEnabled", return_default=True))
    msg.kisaNavigation.bumpImpact = float(self.bump_memory.last_peak)
    msg.kisaNavigation.bumpPassSpeed = float(self.bump_memory.last_pass_speed)
    msg.kisaNavigation.signalDisplay = self.signal_display
    msg.kisaNavigation.leftSec = int(self.distance_countdown_seconds)
    pm.send('kisaNavigation', msg)

  def ingest_packet(self, payload):
    if payload is None:
      return
    self._read_companion_header(payload)

    self.active_count = 80
    received_at = time.monotonic()
    if "goalPosX" in payload and payload.get("goalPosX") is not None and payload.get("goalPosY") is not None:
      self.goalPosX = float(payload.get("goalPosX", self.goalPosX))
      self.goalPosY = float(payload.get("goalPosY", self.goalPosY))
      self.szGoalName = payload.get("szGoalName", self.szGoalName)
    if "nRoadLimitSpeed" in payload:
      self._read_route_guidance(payload, received_at)
    if "latitude" in payload:
      self._read_phone_position(payload, received_at)

  def _read_route_guidance(self, payload, now):
    def int_or_default(value, default):
      return default if value is None else int(value)

    def text_or_default(value):
      return "" if value is None else str(value)

    self.section_average = payload.get("_section_average")
    self.section_camera = bool(payload.get("_section_camera"))
    self.navigation_packet_stamp = now
    self.active_sdi_count = self.active_sdi_count_max
    encoded_limit = int(payload.get("nRoadLimitSpeed", 20))
    raw_kph = (encoded_limit - 20) / 10 if encoded_limit > 200 else encoded_limit
    self.road_limit_raw = raw_kph if 0 < raw_kph <= 140 else 0
    self.road_limit_stamp = now if self.road_limit_raw else None
    # KYD: Preserve the display correction and the existing limit-change counter.
    display_kph = 30 if encoded_limit <= 0 else 115 if encoded_limit == 120 else raw_kph
    if display_kph == self.nRoadLimitSpeed:
      self.nRoadLimitSpeed_counter = 0
    else:
      self.nRoadLimitSpeed_counter += 1
      if self.nRoadLimitSpeed_counter > 5:
        self.nRoadLimitSpeed = display_kph

    for field, default in _SAFETY_FIELD_DEFAULTS:
      setattr(self, field, int_or_default(payload.get(field), default))
    road_category = payload.get("roadcate", payload.get("roadCate"))
    highway = type(road_category) in (int, str) and road_category in (0, 1, "0", "1")
    self.navi_highway_stamp = now if highway else None
    self.roadcate = int_or_default(payload.get("roadcate"), 0)

    for field, key, convert, default in _TURN_FIELDS:
      value = payload.get(key, default)
      if convert is str:
        value = text_or_default(value)
      elif convert is int:
        value = int(value)
      setattr(self, field, value)
    if self.szPosRoadName == "null":
      self.szPosRoadName = ""

    from openpilot.selfdrive.kisapilot.signal_follow import lane_guidance
    self.signal_lane_points = lane_guidance(payload)
    self.turn_speed.lanes, self.turn_speed.current = lane_numbers(payload)
    self.left_restricted = reserved_lane_hint(getattr(self, 'navi_source', ''), payload, self.turn_speed.current)
    self.vpPosPointLatNavi = float(payload.get("vpPosPointLat", 0.0))
    self.vpPosPointLonNavi = float(payload.get("vpPosPointLon", 0.0))
    # KYD: repeated packets carrying a frozen location must not refresh the curve forecast.
    fix = (self.vpPosPointLonNavi, self.vpPosPointLatNavi)
    if fix != self.curve_fix:
      self.curve_fix, self.curve_fix_stamp = fix, now
    if self.vpPosPointLatNavi != 0.0:
      self.last_update_gps_time_navi = self.last_calculate_gps_time = now
      self.nPosAngle = float(payload.get("nPosAngle", self.nPosAngle))

    self.nPosSpeed = float(payload.get("nPosSpeed", self.nPosSpeed))
    self._update_tbt()
    self.tbt_blinker_stamp = now if "nTBTTurnType" in payload and "nTBTDist" in payload else 0.
    self._update_sdi()

  def _read_phone_position(self, payload, now):
    # KYD: Use the phone fix once app route positions have been absent for three seconds.
    def float_or_default(value, default):
      return default if value is None else float(value)

    self.nPosAnglePhone = float_or_default(payload.get("heading"), self.nPosAngle)
    self.phone_latitude = float_or_default(payload.get("latitude"), self.vpPosPointLatNavi)
    self.phone_longitude = float_or_default(payload.get("longitude"), self.vpPosPointLonNavi)
    self.phone_gps_accuracy = float_or_default(payload.get("accuracy"), 0)
    if self.phone_gps_accuracy < 15.0:
      self.phone_gps_frame += 1
    if (now - self.last_update_gps_time_navi) > 3.0:
      self.vpPosPointLatNavi = self.phone_latitude
      self.vpPosPointLonNavi = self.phone_longitude

      self.nPosAngle = self.nPosAnglePhone
      self.last_update_gps_time_phone = self.last_calculate_gps_time = now
      self.nPosSpeed = float(payload.get("gps_speed", 0))
      print(f"phone gps: {self.vpPosPointLatNavi}, {self.vpPosPointLonNavi}, {self.phone_gps_accuracy}, {self.nPosSpeed}")

  def select_source(self, source):
    """Clear guidance tied to the previous app when the selected source changes."""
    self.turn_speed.reset()
    self.route_preview = None
    self.curve_fix = None
    self.curve_fix_stamp = 0.
    self.nGoPosDist = self.nGoPosTime = 0
    self.left_restricted = False
    self.navi_source = source if source in ("tmap", "naver-map") else ""
    self.navi_highway_stamp = None
    self.navigation_packet_stamp = None
    self.section_average = None
    self.section_camera = False
    self.active_count = self.active_sdi_count = 0
    self.nSdiType = self.nSdiPlusType = self.nSdiBlockType = self.nSdiPlusBlockType = -1
    self.nSdiDist = self.nSdiPlusDist = self.nSdiBlockDist = self.nSdiPlusBlockDist = 0
    self.nSdiBlockSpeed = self.nSdiPlusBlockSpeed = 0
    self.nSdiSpeedLimit = self.nSdiPlusSpeedLimit = 0
    self.xSpdType = -1
    self.xSpdLimit = self.xSpdLimit_org = self.xSpdDist = 0
    self.nTBTTurnType = self.nTBTTurnTypeNext = -1
    self.nTBTDist = self.nTBTDistNext = 0
    self.xTurnInfo = self.xTurnInfoNext = -1
    self.xDistToTurn = self.xDistToTurnNext = 0
    self.nSdiSection = 0
    self.signal_lane_points = []
    self.nRoadLimitSpeed = self.nPosSpeed = 0
    self.vpPosPointLatNavi = self.vpPosPointLonNavi = 0
    self.last_update_gps_time_navi = 0
    self.szTBTMainText = self.szTBTMainTextNext = ""
