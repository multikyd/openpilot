"""Bounded following assistance; a signal never becomes a stop/start command."""
import math

from openpilot.selfdrive.kisapilot.nav_signal_input import (
  _position,
  directional_signal as directional_signal,
  normalized_position as normalized_position,
  signal_from_sinf as signal_from_sinf,
  usable_signal as usable_signal,
)


def _offset(lat, lon, target_lat, target_lon):
  north = math.radians(target_lat - lat) * 6371000.0
  east = math.radians(target_lon - lon) * 6371000.0 * math.cos(math.radians(lat))
  return north, east


def lane_guidance(data):
  """Keep bounded, explicit route movements with their own point and distance."""
  items = data.get('aheadLaneInfoData', [])
  items = list(items[:32]) if isinstance(items, list) else []
  items.append(data)
  result = []
  directions = {4: 'straight', 11: 'straight', 202: 'straight',
                12: 'left', 16: 'left', 1000: 'left',
                13: 'right', 19: 'right', 1001: 'right', 14: 'uturn'}
  for item in items:
    if not isinstance(item, dict):
      continue
    try:
      lat, lon = normalized_position(item.get('vpLanePointLat'), item.get('vpLanePointLon'))
      distance = float(item.get('nLaneDist', item.get('nlaneDist')))
      turn = int(item.get('nLaneTurnCode', item.get('nlaneTurnCode')))
      if lat is None or abs(lat) < 1 or abs(lon) < 1 or not math.isfinite(distance) or not 0 <= distance <= 5000:
        continue
      direction = directions.get(turn)
      if direction is None:
        continue
      point = dict(lat=lat, lon=lon, distance=distance, movement=direction)
      if point not in result:
        result.append(point)
    except (ValueError, TypeError, OverflowError):
      continue
  return sorted(result, key=lambda p: p['distance'])[:32]


def matched_lane_movement(nav, distance, lat, lon):
  """Match this signal, not merely the next maneuver on the whole route."""
  points = nav.get('lane_points', [])
  if not isinstance(points, list):
    return None
  matches = []
  valid = []
  for point in points[:32]:
    try:
      plat, plon = float(point['lat']), float(point['lon'])
      pdist = float(point['distance'])
      direction = point['movement']
      if not _position(plat, plon) or not math.isfinite(pdist) or not 0 <= pdist <= 5000 or direction not in ('straight', 'left', 'right', 'uturn'):
        continue
      valid.append((pdist, direction))
      separation = math.hypot(*_offset(lat, lon, plat, plon))
      if separation <= 30 and abs(pdist-distance) <= max(30., distance*.25):
        matches.append((separation, direction))
    except (KeyError, ValueError, TypeError, OverflowError):
      continue
  if not matches:
    return None
  matches.sort()
  direction = matches[0][1]
  # A nearby competing point or a turn before this signal makes attribution unsafe.
  if any(d != direction and sep <= matches[0][0]+10 for sep, d in matches):
    return 'other'
  if any(d in ('left', 'right', 'uturn') and pdist < distance-40 for pdist, d in valid):
    return 'other'
  return direction


def red_approach(signal, now, v_ego):
  """Only fresh straight-through route signals corroborated by vehicle GPS."""
  try:
    age = now - float(signal['ts'])
    if not 0 <= age <= 3.0:
      return False, 'signal_age'
    nav, gps = signal['navigation'], signal['gps']
    context_age = now - float(signal.get('context_ts', signal['ts']))
    if not gps['valid'] or not 0 <= float(gps['age']) + context_age <= 3.0 or not 0 <= float(nav['age']) + context_age <= 3.0:
      return False, 'position_age'
    accuracy = float(gps['accuracy'])
    if not math.isfinite(accuracy) or not 0 < accuracy <= 15.0:
      return False, 'gps_accuracy'
    lat, lon, slat, slon = map(float, (nav['lat'], nav['lon'], signal['lat'], signal['lon']))
    glat, glon = float(gps['lat']), float(gps['lon'])
    if not _position(lat, lon) or not _position(slat, slon) or not _position(glat, glon):
      return False, 'position'
    if math.hypot(*_offset(lat, lon, glat, glon)) > 30.0:
      return False, 'simulation_or_position_mismatch'
    nav_speed, gps_speed = float(nav['speed']) / 3.6, float(gps['speed'])
    if not math.isfinite(nav_speed) or not math.isfinite(gps_speed) or abs(nav_speed - v_ego) > 3.0 or abs(gps_speed - v_ego) > 3.0:
      return False, 'speed_mismatch'
    heading = float(gps['bearing'])
    nav_heading = float(nav['bearing'])
    if not math.isfinite(heading) or not math.isfinite(nav_heading) or abs((heading - nav_heading + 180) % 360 - 180) > 20:
      return False, 'heading'
    north, east = _offset(glat, glon, slat, slon)
    distance = math.hypot(north, east)
    angle = math.radians(heading)
    ahead = north * math.cos(angle) + east * math.sin(angle)
    lateral = abs(east * math.cos(angle) - north * math.sin(angle))
    # Begin coasting earlier on a verified route red; final stopping stays with
    # the existing model/lead controller. Keep position/direction gates intact.
    if not 20 < distance < min(300.0, max(60.0, v_ego * 16.0)) or ahead <= 0 or lateral > 15:
      return False, 'signal_geometry'
    reported = float(signal['distance'])
    reported_now = max(0.0, reported - max(0.0, gps_speed) * age)
    if not math.isfinite(reported) or reported <= 0 or abs(reported_now - distance) > max(25.0, distance * .25):
      return False, 'distance_mismatch'
    turn, turn_distance = int(nav['turn']), float(nav['turn_distance'])
    movement = matched_lane_movement(nav, distance, slat, slon)
    if movement == 'other':
      return False, 'route_direction'
    if movement is None:
      movement = 'straight'
      near_turn = 0 < turn_distance <= distance + 40
      if near_turn and turn in (12, 16, 1000):
        movement = 'left'
      elif near_turn and turn in (13, 19, 1001):
        movement = 'right'
      elif near_turn and turn == 14:
        movement = 'uturn'
      elif turn not in (-1, 0, 11, 202, 12, 16, 1000, 13, 19, 1001, 14):
        return False, 'route_direction'
    light = signal['movements'][movement]
    remaining = float(light['remain']) - age
    if light['state'] != 'RED_LIGHT_ON' or not 2.0 < remaining <= 300:
      return False, movement + '_not_red'
    return True, 'red_ahead'
  except (KeyError, TypeError, ValueError, OverflowError):
    return False, 'invalid_data'


class SignalFollowAssist:
  def __init__(self, enabled=True):
    self.enabled = enabled
    self.strength = 0.0
    self.gap_extra = 0.0
    self.confirm_time = 0.0
    self.last_distance = None
    self.reason = 'inactive'
    self._reset_queue()

  def _reset_queue(self):
    self.queue_track = self.queue_stamp = None
    self.queue_time = 0.

  def _stopped_queue(self, signal, now, speed, lead, other, stamp):
    # KYD: only remove the optional red-light headway behind a stable in-path car.
    # Signal coordinates are a coarse exclusion gate, never a stop-line estimate.
    if (stamp is None or other is None or not 0. <= now-stamp <= .2 or speed > 8.33 or
        not lead.radar or lead.radarTrackId < 0 or not .95 <= lead.modelProb <= 1. or
        not abs(lead.dPath) <= .7 or not abs(lead.vLead) <= .3 or abs(lead.vRel+speed) > .8 or
        not 3. < lead.dRel <= 30. or abs(lead.aLeadK) > .8):
      self._reset_queue()
      return False

    if other.present:
      duplicate = (other.radar and other.radarTrackId == lead.radarTrackId and
                   abs(other.dRel-lead.dRel) < .5 and abs(other.vRel-lead.vRel) < .3)
      if not duplicate and not other.dRel >= lead.dRel+5.:
        self._reset_queue()
        return False

    gps = signal['gps']
    north, east = _offset(float(gps['lat']), float(gps['lon']), float(signal['lat']), float(signal['lon']))
    heading = math.radians(float(gps['bearing']))
    ahead = north*math.cos(heading) + east*math.sin(heading)
    reported = float(signal['distance']) - speed*(now-float(signal['ts']))
    if min(ahead, reported) < lead.dRel + 10. + float(gps['accuracy']):
      self._reset_queue()
      return False

    elapsed = stamp-self.queue_stamp if self.queue_stamp is not None else 0.
    if (lead.radarTrackId != self.queue_track or not 0. <= elapsed <= .2 or
        self.last_distance is None or abs(lead.dRel-self.last_distance-lead.vRel*elapsed) > .5):
      self.queue_time = 0.
    else:
      self.queue_time += elapsed
    self.queue_track, self.queue_stamp = lead.radarTrackId, stamp
    return self.queue_time >= .5

  def update(self, signal, now, dt, v_ego, lead, active, override=False, *, other=None, radar_stamp=None):
    if not self.enabled or not active or override or not 2.0 < v_ego < 22.2:
      self.strength = self.gap_extra = self.confirm_time = 0.0
      self.last_distance = None
      self.reason = 'inactive'
      self._reset_queue()
      return
    valid, self.reason = red_approach(signal, now, v_ego)
    try:
      lead_valid = lead.present and (lead.radar or lead.modelProb > .8) and all(
        math.isfinite(float(x)) for x in (lead.dRel, lead.vRel, lead.aLeadK, lead.vLead)) and 0 < lead.dRel < min(100.0, max(30.0, v_ego * 4.5))
      if lead_valid and self.last_distance is not None and abs(lead.dRel - self.last_distance) > max(3.0, v_ego * .3):
        lead_valid = False
    except (AttributeError, TypeError, ValueError):
      lead_valid = False
    if valid and lead_valid:
      queued = self._stopped_queue(signal, now, v_ego, lead, other, radar_stamp)
    else:
      self._reset_queue()
      queued = False
    self.last_distance = float(lead.dRel) if lead_valid else None
    self.confirm_time = min(1.0, self.confirm_time + dt) if valid else 0.0
    # A verified red signal can suppress acceleration without a lead.
    target = 1.0 if self.confirm_time >= .3 else 0.0
    self.strength += max(-.4 * dt, min(.8 * dt, target - self.strength))
    slowing = lead_valid and (lead.aLeadK < -.4 or lead.vRel < -.5 or lead.vLead < 2.0)
    # Extra distance is v_ego * gap_extra, vanishing near standstill.
    fade = max(0.0, min(1.0, (v_ego - 2.0) / 2.0))
    gap_target = .25 * self.strength * fade if valid and slowing and not queued else 0.0
    release_rate = .20 if queued else .10
    self.gap_extra += max(-release_rate * dt, min(.075 * dt, gap_target - self.gap_extra))
    if target:
      self.reason = 'active_follow' if slowing else 'active_coast'
      if queued:
        self.reason = 'active_queue'

  def cruise_accel(self, normal_max):
    return min(normal_max, normal_max * (1.0 - self.strength) + min(normal_max, 0.0) * self.strength)
