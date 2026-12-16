import math
import os

from opendbc import DBC_PATH, get_generated_dbcs
from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.car.hyundai.corner_tracks import CornerObjectTrackIdManager, deduplicate_corner_candidates
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import DBC, HyundaiFlags, HyundaiExtFlags
from opendbc.car.interfaces import RadarInterfaceBase
from openpilot.common.params import Params

SCC_TID = 0
RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32
RADAR_START_ADDR_CANFD1 = 0x210
RADAR_MSG_COUNT1 = 16
RADAR_START_ADDR_CANFD2 = 0x3A5 # Group 2, Group 1: 0x210
RADAR_MSG_COUNT2 = 32
RADAR_START_ADDR_CANFD3 = 0x400
RADAR_MSG_COUNT3 = 30
CORNER_OBJECT_235_START_ADDR = 0x235
CORNER_OBJECT_235_MSG_COUNT = 20
CORNER_OBJECT_235_TRACK_ID_OFFSET = 200
CORNER_OBJECT_235_DBC = 'hyundai_canfd_corner_radar_235_generated'
CORNER_OBJECT_180_START_ADDR = 0x180
CORNER_OBJECT_180_MSG_COUNT = 5
CORNER_OBJECT_180_SLOTS_PER_MSG = 2
CORNER_OBJECT_180_TRACK_ID_OFFSET = 240
CORNER_OBJECT_180_DBC = 'hyundai_canfd_corner_radar_180_generated'

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/

def get_radar_can_parser(CP, radar_tracks, msg_start_addr, msg_count):
  if not radar_tracks:
    return None
  # KYD: raw tracks use different DBCs and bus assignments on CAN and CAN FD.
  messages = [(f"RADAR_TRACK_{addr:x}", 20) for addr in range(msg_start_addr, msg_start_addr + msg_count)]
  if CP.flags & HyundaiFlags.CANFD:
    return CANParser('hyundai_canfd_radar_generated', messages, CanBus(CP).ACAN)
  return CANParser('hyundai_kia_mando_front_radar_generated', messages, 1)


def _create_corner_parser(CP, enabled, dbc_name, prefix, start_address, count):
  # KYD: both corner formats use the ADAS bus and run at 33 Hz.
  if not enabled or not CP.flags & HyundaiFlags.CANFD:
    return None
  path = os.path.join(DBC_PATH, f"{dbc_name}.dbc")
  if not os.path.exists(path) and dbc_name not in get_generated_dbcs():
    carlog.warning(f"RadarInterface: missing {dbc_name}.dbc, {start_address:#x} corner radar disabled")
    return None

  messages = [(f"{prefix}_{address:x}", 33) for address in range(start_address, start_address + count)]
  return CANParser(dbc_name, messages, CanBus(CP).ACAN)


def get_corner_object_can_parser(CP, enabled):
  parser = _create_corner_parser(CP, enabled, CORNER_OBJECT_235_DBC, "SIDE_DETECTION_TRACK",
                                 CORNER_OBJECT_235_START_ADDR, CORNER_OBJECT_235_MSG_COUNT)
  if parser is None:
    return None

  # KYD: stable corner track IDs depend on the identity and age fields.
  required = {"DETECTION_TRACK_TAG", "DETECTION_LIFETIME", "DETECTION_CONFIDENCE", "DETECTION_FORWARD_M", "DETECTION_SIDEWAYS_M",
              "DETECTION_FORWARD_MPS", "DETECTION_SIDEWAYS_MPS", "DETECTION_FORWARD_MPS2"}
  for address in range(CORNER_OBJECT_235_START_ADDR, CORNER_OBJECT_235_START_ADDR + CORNER_OBJECT_235_MSG_COUNT):
    name = f"SIDE_DETECTION_TRACK_{address:x}"
    missing = required.difference(parser.vl[name])
    if missing:
      carlog.warning(f"RadarInterface: {CORNER_OBJECT_235_DBC} {name} missing {sorted(missing)}; 0x235 corner radar disabled")
      return None
  return parser


def get_corner_object_180_can_parser(CP, enabled):
  return _create_corner_parser(CP, enabled, CORNER_OBJECT_180_DBC, "SIDE_DETECTIONS_PAIR",
                               CORNER_OBJECT_180_START_ADDR, CORNER_OBJECT_180_MSG_COUNT)


def _make_factory_lead_parser(CP):
  # KYD: parse the SCC lead on the bus that carries factory cruise.
  buses = CanBus(CP)
  is_camera_scc = CP.flags & (HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD_CAMERA_SCC)
  bus = buses.CAM if is_camera_scc else buses.ECAN
  message = "SCC_CONTROL" if CP.flags & HyundaiFlags.CANFD else "SCC11"
  return CANParser(DBC[CP.carFingerprint][Bus.pt], [(message, 50)], bus)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    
    # KYD: Hyundai uses separate forward-track, SCC, and corner radar CAN streams.
    self.canfd = bool(CP.flags & HyundaiFlags.CANFD)
    layout = (RADAR_START_ADDR, RADAR_MSG_COUNT, False, False)
    if self.canfd:
      # KYD: the dual-object layout takes precedence if both groups are advertised.
      groups = (
        (HyundaiExtFlags.RADAR_GROUP1.value, (RADAR_START_ADDR_CANFD1, RADAR_MSG_COUNT1, True, False)),
        (HyundaiExtFlags.RADAR_GROUP3.value, (RADAR_START_ADDR_CANFD3, RADAR_MSG_COUNT3, False, True)),
      )
      layout = next((config for flag, config in groups if CP.extFlags & flag),
                    (RADAR_START_ADDR_CANFD2, RADAR_MSG_COUNT2, False, False))
    self.radar_start_addr, self.radar_msg_count, self.radar_group1, self.radar_group3 = layout

    self.params = Params()
    self.radar_tracks = self.params.get("FrontRadarTrackMode") >= 1
    self.corner_object_tracks = bool(CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_235.value) and self.params.get("CornerRadarMode") > 0
    self.corner_object_180_tracks = bool(CP.extFlags & HyundaiExtFlags.CORNER_RADAR_OBJECTS_180.value) and self.params.get("CornerRadarMode") > 0
    self.updated_tracks = set()
    self.updated_scc = set()
    self.updated_corner_objects = set()
    self.updated_corner_objects_180 = set()
    self.corner_object_missed_updates = 0
    self.corner_object_180_missed_updates = 0
    self.corner_object_ids = CornerObjectTrackIdManager()
    self.rcp_tracks = get_radar_can_parser(CP, self.radar_tracks, self.radar_start_addr, self.radar_msg_count)
    self.rcp_corner_objects = get_corner_object_can_parser(CP, self.corner_object_tracks)
    self.rcp_corner_objects_180 = get_corner_object_180_can_parser(CP, self.corner_object_180_tracks)
    use_scc_parser = not (self.radar_tracks and not self.canfd and not (CP.flags & HyundaiFlags.CAMERA_SCC))
    self.rcp_scc = _make_factory_lead_parser(CP) if use_scc_parser else None
    self.trigger_msg_scc = 416 if self.canfd else 0x420

    self.trigger_msg_tracks = self.radar_start_addr + self.radar_msg_count - 1
    self.trigger_msg_corner_objects = CORNER_OBJECT_235_START_ADDR + CORNER_OBJECT_235_MSG_COUNT - 1
    self.trigger_msg_corner_objects_180 = CORNER_OBJECT_180_START_ADDR + CORNER_OBJECT_180_MSG_COUNT - 1
    self.track_id = 0

    self.corner_objects_available = self.rcp_corner_objects is not None or self.rcp_corner_objects_180 is not None
    self.radar_off_can = CP.radarUnavailable and not self.corner_objects_available

    self.vRel_last = 0
    self.dRel_last = 0

    # KYD: preserve slot order across the front, SCC, and two corner streams.
    front_slots = self.radar_msg_count * (2 if self.radar_group1 else 1)
    self._initialize_track_slots(32, front_slots)
    self.pts[SCC_TID] = structs.RadarData.RadarPoint()
    self.pts[SCC_TID].trackId = SCC_TID
    self._initialize_track_slots(CORNER_OBJECT_235_TRACK_ID_OFFSET, CORNER_OBJECT_235_MSG_COUNT)
    self._initialize_track_slots(CORNER_OBJECT_180_TRACK_ID_OFFSET,
                                 CORNER_OBJECT_180_MSG_COUNT * CORNER_OBJECT_180_SLOTS_PER_MSG)

    self.frame = 0


  def _initialize_track_slots(self, first_id, count):
    for track_id in range(first_id, first_id + count):
      point = structs.RadarData.RadarPoint()
      self.pts[track_id] = point
      point.measured = False
      point.trackId = track_id

  @staticmethod
  def _collect_radar_messages(parser, pending, can_strings, trigger=None):
    if parser is None:
      return False

    pending.update(parser.update(can_strings))
    return trigger in pending if trigger is not None else False

  @staticmethod
  def _refresh_corner_stream(pending, missed, decode, clear):
    if pending:
      decode(pending)
      return 0

    missed += 1
    if missed > 10:
      clear()
    return missed

  def update(self, can_strings):
    # KYD: Only front-track or SCC cadence publishes RadarData; corner frames can arrive independently.
    parsers = (self.rcp_tracks, self.rcp_scc, self.rcp_corner_objects, self.rcp_corner_objects_180)
    if self.radar_off_can or all(parser is None for parser in parsers):
      return super().update(can_strings)

    self.frame += 1
    self._collect_radar_messages(self.rcp_scc, self.updated_scc, can_strings)
    track_ready = self.radar_tracks and self._collect_radar_messages(
      self.rcp_tracks, self.updated_tracks, can_strings, self.trigger_msg_tracks)
    corner_ready = self._collect_radar_messages(
      self.rcp_corner_objects, self.updated_corner_objects, can_strings, self.trigger_msg_corner_objects)
    corner_180_ready = self._collect_radar_messages(
      self.rcp_corner_objects_180, self.updated_corner_objects_180, can_strings, self.trigger_msg_corner_objects_180)
    scc_ready = not self.radar_tracks and self.frame % 5 == 0 and self.rcp_scc is not None

    if track_ready:
      self._update_front_tracks()
      self.updated_tracks.clear()

    self._consume_corner_frames(corner_ready, corner_180_ready)

    if not (track_ready or scc_ready):
      return None

    if self.rcp_scc is not None:
      self._refresh_factory_lead()
    if self.rcp_corner_objects is not None:
      self.corner_object_missed_updates = self._refresh_corner_stream(
        self.updated_corner_objects, self.corner_object_missed_updates,
        self._update_corner_objects, self._clear_corner_objects)
    if self.rcp_corner_objects_180 is not None:
      self.corner_object_180_missed_updates = self._refresh_corner_stream(
        self.updated_corner_objects_180, self.corner_object_180_missed_updates,
        self._update_corner_objects_180, self._clear_corner_objects_180)
    self.updated_scc.clear()
    self.updated_corner_objects.clear()
    self.updated_corner_objects_180.clear()

    # KYD: On configurations with corner radar, a missing SCC stream is not a CAN error.
    checked_parsers = (self.rcp_tracks if self.radar_tracks else None,
                       self.rcp_scc if not self.corner_objects_available else None,
                       self.rcp_corner_objects, self.rcp_corner_objects_180)
    ret = structs.RadarData()
    if any(parser is not None and not parser.can_valid for parser in checked_parsers):
      ret.errors.canError = True
    ret.points = list(self.pts.values())
    return ret

  def _consume_corner_frames(self, single_ready, pair_ready):
    # KYD: Finish a complete corner batch even when front radar is not publishing this cycle.
    if single_ready:
      pending = self.updated_corner_objects
      self._update_corner_objects(pending)
      self.corner_object_missed_updates = 0
      pending.clear()
    if pair_ready:
      pending = self.updated_corner_objects_180
      self._update_corner_objects_180(pending)
      self.corner_object_180_missed_updates = 0
      pending.clear()

  def _write_track_measurement(self, track_id, measurement):
    point = self.pts[track_id]
    point.measured = measurement is not None
    if measurement is None:
      measurement = (0., 0., 0., float('nan'), 0.)
    point.dRel, point.yRel, point.vRel, point.aRel, point.yvRel = measurement
    point.vLead = point.vRel + self.v_ego

  @staticmethod
  def _decode_dual_track(msg, slot):
    if not msg[f'VALID_CNT{slot}'] > 10:
      return None
    return (msg[f'LONG_DIST{slot}'], msg[f'LAT_DIST{slot}'], msg[f'REL_SPEED{slot}'],
            msg[f'REL_ACCEL{slot}'], msg[f'LAT_SPEED{slot}'])

  def _decode_front_track(self, msg):
    if self.radar_group1:
      return self._decode_dual_track(msg, 1)
    if self.radar_group3:
      # KYD: Group 3's empty-slot value is 204.7 m. Measure valid objects to their rear surface.
      if not msg['LONG_DIST'] < 204.7:
        return None
      distance = max(0.0, msg['LONG_DIST'] - msg['OBJECT_LENGTH'] * 0.5 - 0.1)
      return distance, msg['LAT_DIST'], msg['REL_SPEED'], float('nan'), 0.
    if self.canfd:
      if msg['VALID_CNT'] > 10:
        return msg['LONG_DIST'], msg['LAT_DIST'], msg['REL_SPEED'], msg['REL_ACCEL'], msg['LAT_SPEED']
      return None
    if msg['STATE'] not in (3, 4):
      return None

    azimuth = math.radians(msg['AZIMUTH'])
    distance = msg['LONG_DIST']
    return math.cos(azimuth) * distance, 0.5 * -math.sin(azimuth) * distance, msg['REL_SPEED'], msg['REL_ACCEL'], 0.

  def _update_front_tracks(self):
    for slot in range(self.radar_msg_count):
      msg = self.rcp_tracks.vl[f"RADAR_TRACK_{self.radar_start_addr + slot:x}"]
      self._write_track_measurement(32 + slot, self._decode_front_track(msg))
      if self.radar_group1:
        # KYD: The second object in each frame keeps its separate track ID range.
        self._write_track_measurement(32 + self.radar_msg_count + slot, self._decode_dual_track(msg, 2))

  def _update_corner_objects(self, updated_messages):
    if self.rcp_corner_objects is None:
      return
    if not updated_messages:
      self._clear_corner_objects()
      return

    parser = self.rcp_corner_objects
    now = parser._last_update_nanos*1e-9
    candidates = []
    for slot, addr in enumerate(range(CORNER_OBJECT_235_START_ADDR, CORNER_OBJECT_235_START_ADDR + CORNER_OBJECT_235_MSG_COUNT)):
      t_id = CORNER_OBJECT_235_TRACK_ID_OFFSET + slot
      self._reset_radar_slot(t_id)
      name = f"SIDE_DETECTION_TRACK_{addr:x}"
      stamp = max(parser.ts_nanos.get(name, {}).values(), default=0)*1e-9
      # A live bus does not make a cached object slot fresh.
      if stamp <= 0 or not 0. <= now-stamp <= .10:
        continue
      msg = parser.vl[name]
      measurement = self._read_corner_measurement(msg, "DETECTION_")
      if not all(math.isfinite(value) for value in measurement) or not self._valid_corner_slot(msg["DETECTION_CONFIDENCE"], measurement):
        continue
      candidates.append((t_id, int(msg["DETECTION_TRACK_TAG"]), int(msg["DETECTION_LIFETIME"]), int(msg["DETECTION_CONFIDENCE"]), *measurement))
    candidates = deduplicate_corner_candidates(candidates)
    assignments = self.corner_object_ids.assign(candidates, now)
    for t_id, _, _, _, d_rel, y_rel, v_rel, yv_rel, a_rel in candidates:
      point = self.pts[t_id]
      point.trackId = assignments[t_id]
      point.measured = True
      point.dRel, point.yRel, point.vRel = d_rel, y_rel, v_rel
      point.vLead, point.aRel, point.yvRel = v_rel+self.v_ego, a_rel, yv_rel

  def _update_corner_objects_180(self, updated_messages):
    if self.rcp_corner_objects_180 is None:
      return

    if not updated_messages:
      self._clear_corner_objects_180()
      return

    for msg_index, addr in enumerate(range(CORNER_OBJECT_180_START_ADDR, CORNER_OBJECT_180_START_ADDR + CORNER_OBJECT_180_MSG_COUNT)):
      msg = self.rcp_corner_objects_180.vl[f"SIDE_DETECTIONS_PAIR_{addr:x}"]
      for slot_index in range(CORNER_OBJECT_180_SLOTS_PER_MSG):
        t_id = CORNER_OBJECT_180_TRACK_ID_OFFSET + msg_index * CORNER_OBJECT_180_SLOTS_PER_MSG + slot_index
        prefix = f"TARGET_{slot_index + 1}_"
        measurement = self._read_corner_measurement(msg, prefix)
        if not self._valid_corner_slot(msg[f"{prefix}CONFIDENCE"], measurement):
          self._reset_radar_slot(t_id)
          continue

        point = self.pts[t_id]
        point.measured = True
        point.dRel, point.yRel, point.vRel, point.yvRel, point.aRel = measurement
        point.vLead = point.vRel + self.v_ego

  @staticmethod
  def _read_corner_measurement(frame, prefix):
    # KYD: the corner layouts share motion fields, with a prefix for each slot.
    return tuple(frame[prefix + field] for field in ("FORWARD_M", "SIDEWAYS_M", "FORWARD_MPS", "SIDEWAYS_MPS", "FORWARD_MPS2"))

  @staticmethod
  def _valid_corner_slot(quality, measurement):
    d_rel, y_rel, v_rel, _, _ = measurement
    return quality > 0 and 0.2 < d_rel < 180.0 and abs(y_rel) < 40.0 and v_rel > -99.0

  def _reset_radar_slot(self, t_id):
    # An inactive CAN slot must not reset a live filter sharing its old ID.
    point = self.pts[t_id]
    point.trackId = t_id
    point.measured = False
    point.dRel, point.yRel, point.vRel = 0, 0, 0
    point.vLead = self.v_ego
    point.aRel, point.yvRel = float('nan'), 0

  def _clear_corner_objects(self):
    self.corner_object_ids.clear()
    for slot in range(CORNER_OBJECT_235_MSG_COUNT):
      self._reset_radar_slot(CORNER_OBJECT_235_TRACK_ID_OFFSET + slot)

  def _clear_corner_objects_180(self):
    for slot in range(CORNER_OBJECT_180_MSG_COUNT * CORNER_OBJECT_180_SLOTS_PER_MSG):
      self._reset_radar_slot(CORNER_OBJECT_180_TRACK_ID_OFFSET + slot)

  def _refresh_factory_lead(self):
    # KYD: SCC targets keep the existing plausibility checks and reset on target jumps.
    msg = self.rcp_scc.vl["SCC_CONTROL" if self.canfd else "SCC11"]
    distance, speed = msg['ACC_ObjDist'], msg['ACC_ObjRelSpd']
    jumped = abs(distance - self.dRel_last) > 3 or abs(speed - self.vRel_last) > 1
    valid = not jumped and distance < 150 and (distance > 0 if self.canfd else msg['ACC_ObjStatus'])
    measurement = None
    if valid:
      lateral = 0. if self.canfd else -msg['ACC_ObjLatPos']  # left is negative in car coordinates
      measurement = (distance, lateral, speed, float('nan'), 0.)
    self._write_track_measurement(SCC_TID, measurement)
    if valid:
      self.pts[SCC_TID].vLead = speed + self.v_ego
    self.dRel_last, self.vRel_last = distance, speed
