"""Local, directional bump memory. Thresholds are provisional, not height estimates."""
import math
import time
from collections import deque

MAX_RECORDS = 256
SPEED_LEARNING_PASSES = 2
SMOOTH_PEAK = 1.5  # m/s^2, gravity-projected, high-pass acceleration
ROUGH_PEAK = 3.0
UNKNOWN_PEAK = 3.5
MIN_LEARNED_SPEED = 15
MAX_BUMP_SPEED = 45  # existing manual setting and passage detection range
MAX_LEARNED_SPEED = 40  # km/h; only repeated eligible smooth passes raise a target


def offset(lat, lon, heading, meters):
  angle = math.radians(heading)
  return (lat + math.cos(angle) * meters / 111320,
          lon + math.sin(angle) * meters / (111320 * max(.1, math.cos(math.radians(lat)))))


def relative(lat, lon, heading, record):
  north = (record['lat'] - lat) * 111320
  east = (record['lon'] - lon) * 111320 * math.cos(math.radians(lat))
  angle = math.radians(heading)
  return north * math.cos(angle) + east * math.sin(angle), east * math.cos(angle) - north * math.sin(angle)


def direction_matches(a, b):
  return abs((a - b + 180) % 360 - 180) <= 25


class BumpMemory:
  def __init__(self, data=None):
    self.records = []
    if isinstance(data, dict) and data.get('version') == 1 and isinstance(data.get('records'), list):
      for r in data.get('records', [])[-MAX_RECORDS:]:
        try:
          vals = [float(r[k]) for k in ('lat', 'lon', 'heading', 'target')]
          if not all(math.isfinite(v) for v in vals) or not (-90 < vals[0] < 90 and -180 < vals[1] < 180):
            continue
          clean = dict(r)
          clean.update(zip(('lat', 'lon', 'heading', 'target'), vals))
          clean['target'] = max(MIN_LEARNED_SPEED, min(MAX_LEARNED_SPEED, clean['target']))
          clean['passes'] = max(0, int(r.get('passes', 0)))
          clean['smooth'] = max(0, min(SPEED_LEARNING_PASSES - 1, int(r.get('smooth', 0))))
          clean['confirmed'] = bool(r.get('confirmed', False))
          # Old aggregate pass counts cannot prove repeated physical impacts.
          clean['physical_passes'] = max(0,min(100,int(r.get('physical_passes',0))))
          clean['clear_passes'] = max(0,min(2,int(r.get('clear_passes',0))))
          # Recover legacy impact provenance when it is supported by the saved peak.
          peak = float(r.get('last_peak', 0))
          clean['impact_learned'] = bool(r.get('impact_learned', False)) or (math.isfinite(peak) and peak >= ROUGH_PEAK)
          cap = float(r.get('manual_cap', 50))
          if not math.isfinite(cap):
            continue
          clean['manual_cap'] = max(MIN_LEARNED_SPEED, min(50, cap))
          self.records.append(clean)
        except (KeyError, TypeError, ValueError, OverflowError):
          continue
    self.gravity = None
    self.sensor_start = self.sensor_last = None
    self.samples = deque(maxlen=1600)
    self.vertical = deque(maxlen=1600)
    self.pitch_rates = deque(maxlen=160)
    self.position = None
    self.pending = None
    self.cooldowns = {}
    self.passage_observed = {}
    self.notice = ''
    self.notice_until = 0
    self.sound_seq = 0
    self.sound_last = -100
    self.dirty = False
    self.manual_until = 0
    self.base = 30
    self.raise_limit = 15
    self.last_peak = self.last_pass_speed = 0.0
    self.override_events = []

  def export(self):
    return {'version': 1, 'records': self.records}

  def sensor(self, stamp, vector):
    if len(vector) != 3 or not all(math.isfinite(x) for x in vector):
      return
    norm = math.sqrt(sum(x*x for x in vector))
    if not (1 < norm < 40) or (self.sensor_last is not None and stamp <= self.sensor_last):
      return
    dt = .01 if self.sensor_last is None else stamp - self.sensor_last
    if self.gravity is None or dt > .3:
      self.gravity = list(vector)
      self.sensor_start = stamp
    self.sensor_last = stamp
    gnorm = math.sqrt(sum(x*x for x in self.gravity))
    vertical = sum((v-g)*g for v, g in zip(vector, self.gravity)) / max(gnorm, 1)
    alpha = min(dt / 3, 1)
    self.gravity = [g + alpha*(v-g) for v, g in zip(vector, self.gravity)]
    if stamp - self.sensor_start >= 2:
      self.samples.append((stamp, abs(vertical)))
      self.vertical.append((stamp, vertical))

  def pitch_sample(self, stamp, rate):
    if math.isfinite(stamp) and math.isfinite(rate) and (not self.pitch_rates or stamp > self.pitch_rates[-1][0]):
      self.pitch_rates.append((stamp, rate))

  def front_profile(self, stamp, speed):
    # Separate the leading edge from the rear axle. Rates are vehicle
    # response proxies, not road grade. Use elapsed time, not sample counts.
    end = stamp + min(.18, 1.8 / max(speed / 3.6, 1.))
    vertical = [(t, a) for t, a in self.vertical if stamp-.12 <= t <= end]
    pitch = [(t, r) for t, r in self.pitch_rates if stamp-.2 <= t <= end+.08]
    if (len(vertical) < 8 or vertical[0][0] > stamp-.06 or vertical[-1][0] < end-.05 or
        any(b-a > .05 for (a, _), (b, _) in zip(vertical, vertical[1:])) or
        len(pitch) < 3 or pitch[0][0] > stamp or pitch[-1][0] < stamp+.06 or
        any(b-a > .16 for (a, _), (b, _) in zip(pitch, pitch[1:]))):
      return None
    # A finite difference over 30-60 ms rejects single-tick timing noise.
    jerk = max((abs(y-x)/(b-a) for a, x in vertical for b, y in vertical if .03 <= b-a <= .06), default=0.)
    peak = max(abs(v) for _, v in vertical)
    rate = max(abs(r) for _, r in pitch)
    # Require a sustained vertical pulse and nose rise together. At higher
    # speeds use a higher jerk threshold for the additional site penalty.
    sharp = (sum(abs(v) >= 2. for _, v in vertical) >= 2 and
             jerk >= 45. * max(.8, speed/30.) and max(r for _, r in pitch) >= .07)
    return dict(peak=round(peak, 3), jerk=round(jerk, 2), pitch_rate=round(rate, 4),
                speed=round(speed, 1), sharp=sharp, smooth=peak < SMOOTH_PEAK and jerk < 30. and rate < .1)

  def gps(self, stamp, lat, lon, heading, accuracy):
    if (all(math.isfinite(v) for v in (stamp, lat, lon, heading, accuracy)) and
        -90 < lat < 90 and -180 < lon < 180 and (lat != 0 or lon != 0) and 0 < accuracy <= 8):
      self.position = (stamp, lat, lon, heading)
    else:
      self.position = None

  def _find(self, lat, lon, heading):
    closest = None
    best = 12
    for r in self.records:
      if direction_matches(heading, r['heading']):
        along, cross = relative(lat, lon, heading, r)
        dist = math.hypot(along, cross)
        if all(isinstance(r.get(k), (int, float)) and math.isfinite(r[k]) for k in ('map_lat', 'map_lon')):
          anchor = dict(lat=r['map_lat'], lon=r['map_lon'])
          dist = min(dist, math.hypot(*relative(lat, lon, heading, anchor)))
        if dist < best:
          best, closest = dist, r
    return closest

  def _record(self, lat, lon, heading, known):
    r = self._find(lat, lon, heading)
    if r is None:
      r = dict(lat=lat, lon=lon, heading=heading, target=max(MIN_LEARNED_SPEED, min(MAX_LEARNED_SPEED, self.base)), confirmed=known,
               passes=0, smooth=0, manual_cap=50, impact_learned=not known, physical_passes=0, clear_passes=0)
      self.records.append(r)
      if len(self.records) > MAX_RECORDS:
        self.records.pop(0)
      self.dirty = True
    elif known and not r['confirmed']:
      r['confirmed'] = True
      self.dirty = True
    return r

  def observe_passage(self, event, position_accurate=True):
    record = self._find(event['lat'], event['lon'], event['heading'])
    if record is None or not record['confirmed']:
      return False
    if event['time']-self.passage_observed.get(id(record), -100.) < 60.:
      return False
    self.passage_observed[id(record)] = event['time']
    self.cooldowns[id(record)] = event['time']
    if self.pending is not None and self.pending['record'] is record:
      self.pending['crossing'], self.pending['speed'] = event['impact_time'], event['speed']
      self.pending['sensor_crossing'] = True
      if 'front_time' in event:
        self.pending['front_time'] = event['front_time']
    if not position_accurate:
      return False
    record.setdefault('map_lat', record['lat']);record.setdefault('map_lon', record['lon'])
    observation = [event['observed_lat'], event['observed_lon']]
    history = record.get('location_observations', [])
    history = history if isinstance(history, list) else []
    history = [p for p in history if isinstance(p, list) and len(p)==2 and
               all(isinstance(v, (float, int)) and math.isfinite(v) for v in p)][-4:]
    history.append(observation);record['location_observations'] = history
    self.dirty = True
    if len(history) < 3:
      return False
    # Repeated independent passes must agree before moving a learned location.
    lat = sorted(p[0] for p in history)[len(history)//2]
    lon = sorted(p[1] for p in history)[len(history)//2]
    point = dict(lat=lat, lon=lon)
    if max(math.hypot(*relative(p[0], p[1], 0., point)) for p in history) > 4.:
      return False
    along, cross = relative(record['map_lat'], record['map_lon'], record['heading'], point)
    if abs(cross) > 3.:
      return False
    # Correct travel distance, not the road's lateral position from GPS scatter.
    lat, lon = offset(record['map_lat'], record['map_lon'], record['heading'], along)
    point = dict(lat=lat, lon=lon)
    bias = math.hypot(*relative(record['map_lat'], record['map_lon'], 0., point))
    if bias > 12.:
      return False
    movement = math.hypot(*relative(record['lat'], record['lon'], 0., point))
    weight = min(1., 2./max(movement, .001))
    record['lat'] += weight*(lat-record['lat']);record['lon'] += weight*(lon-record['lon'])
    record['position_corrected'] = True
    return True

  def _notify(self, now, text):
    self.notice, self.notice_until = text, now + 5

  def _override_candidate(self, record, peak, speed, seconds, eligible, now, ceiling):
    # Only repeated, independent, smooth pedal overrides may raise this site's target.
    if seconds + 1e-9 < .3:
      return
    event = dict(lat=record['lat'], lon=record['lon'], heading=record['heading'],
                 speed=round(speed, 1), peak=round(peak, 3), pedal_seconds=round(seconds, 2))
    history = record.get('override_passes', [])
    history = history if isinstance(history, list) else []
    stamp = time.time()
    history = [p for p in history if isinstance(p, dict) and p.get('front_smooth') is True and
               all(isinstance(p.get(k), (int, float)) and math.isfinite(p[k]) for k in ('time', 'speed', 'peak')) and
               0 <= stamp-p['time'] <= 90*86400 and 10 <= p['speed'] <= 80 and 0 <= p['peak'] < SMOOTH_PEAK]
    # KYD: only the latest independent approach can pair with this one.
    history = [p for p in history if p['speed'] >= record['target'] + 5.][1-SPEED_LEARNING_PASSES:]
    reason = ('context_excluded' if not eligible else 'impact_not_smooth' if peak >= SMOOTH_PEAK else
              'not_faster_than_target' if speed < record['target']+5 else
              'same_encounter' if history and stamp-history[-1]['time'] < 60 else '')
    adjustment = None
    if not reason:
      history.append(dict(time=stamp, speed=round(speed, 1), peak=round(peak, 3), front_smooth=True))
      record['override_passes'] = history
      speeds = [p['speed'] for p in history]
      if len(history) == SPEED_LEARNING_PASSES and max(speeds)-min(speeds) <= 5:
        median = sum(speeds) / len(speeds)
        # A brake target such as 23 must also be able to recover after two 28 km/h passes.
        observed = max(record['target'] + 5, math.floor(median/5)*5)
        proposed = min(ceiling, observed)
        if proposed >= record['target'] + 5:
          adjustment = dict(speed=proposed, previous_target=record['target'],
                            passes=len(history), time=stamp, observed_speed=round(median, 1))
          record['override_adjustment'] = adjustment
          record['manual_cap'] = max(record['manual_cap'], proposed)
          record['target'] = proposed
          record.pop('override_passes')
          self._notify(now, f"방지턱 목표 {proposed:.0f} 적용 · 반복 페달 {len(history)}회")
      self.dirty = True
    event.update(reason=reason or 'recorded', passes=len(history), adjustment=adjustment)
    self.override_events.append(event)

  def finish_pass(self, record, peak, above, samples, speed, manual, eligible, now,
                  override_seconds=0., override_eligible=False, *, brake_override=False, road_limit=None, front=None):
    # Missing/undersampled IMU must never count as a smooth pass.
    if samples < 15 or speed < 10 or not all(math.isfinite(v) for v in (peak, speed)):
      return
    record['passes'] += 1
    if record['passes'] >= 2:
      record['confirmed'] = True
    old = record['target']
    ceiling = min(MAX_LEARNED_SPEED, self.base + self.raise_limit)
    if road_limit is not None and math.isfinite(road_limit) and road_limit > 0:
      ceiling = min(ceiling, road_limit)
    record['last_front'] = front
    sharp = front is not None and front['sharp']
    smooth = front is not None and front['smooth'] and peak < SMOOTH_PEAK
    physical = peak >= ROUGH_PEAK and above >= 2
    if physical:
      record['physical_passes'] = min(100,record.get('physical_passes',0)+1)
      record['clear_passes'] = 0
    elif smooth and speed >= max(20.,old-2.):
      # A clear pass is evidence even if the driver pressed the accelerator.
      # Do not count a crawl as proof that a real bump has disappeared.
      record['clear_passes'] = min(2,record.get('clear_passes',0)+1)
    lowered_by_brake = brake_override and speed < old - 1.
    # KYD: brake feedback or a non-smooth crossing invalidates earlier acceleration evidence.
    if brake_override or not smooth:
      record.pop('override_passes', None)
    if lowered_by_brake:
      record['manual_cap'] = min(record['manual_cap'], max(MIN_LEARNED_SPEED, round(speed)))
      record['target'] = min(old, record['manual_cap'])
      record['smooth'] = 0
    # A sustained hard impact reduces the target even after a driver's slowdown.
    if physical or sharp:
      record['impact_learned'] = True
      # Keep the original rough-pass and brake reductions. A sharp entry
      # costs two more km/h relative to the impact target, not the pedal cap.
      baseline = min(old - 5, math.floor((speed - 5)/5)*5) if physical else round(min(old, speed)) - 5
      if physical and lowered_by_brake:
        baseline = min(baseline, record['target'] - 5)
      record['target'] = max(MIN_LEARNED_SPEED, min(record['target'], baseline - (2 if sharp else 0)))
      record['smooth'] = 0
      self._notify(now, f"큰 충격 · 다음 {record['target']:.0f}")
    elif lowered_by_brake:
      self._notify(now, f"브레이크 개입 · 다음 {record['target']:.0f}")
    elif smooth and eligible and not manual and abs(speed-old) <= 2:
      record['smooth'] += 1
      if record['smooth'] >= SPEED_LEARNING_PASSES:
        record['target'] = max(old, min(old + 5, ceiling, record['manual_cap']))
        record['smooth'] = 0
      self._notify(now, f"부드러움 · 다음 {record['target']:.0f}")
    else:
      record['smooth'] = 0
      self._notify(now, f"목표 유지 {record['target']:.0f}")
    record['last_peak'] = round(peak, 3)
    record['last_speed'] = round(speed, 1)
    record['last_manual'] = bool(manual)
    record['last_time'] = now  # diagnostic monotonic only; never persisted as a cooldown
    self.dirty = True
    self.last_peak, self.last_pass_speed = peak, speed
    self._override_candidate(record, peak, speed, override_seconds, override_eligible and not brake_override and smooth, now, ceiling)

  def tick(self, now, speed, nav_distance=None, manual=False, eligible=False,
           gas_pressed=False, override_eligible=False, brake_pressed=False, road_limit=None, passage_active=False,
           *, brake_learning_eligible=False):
    if manual:
      self.manual_until = now + 12
    if self.position is None or not (0 <= now-self.position[0] <= 1) or not math.isfinite(speed) or speed < 3:
      self.pending = None
      return None
    stamp, lat, lon, heading = self.position
    # Align latest GPS reception with current vehicle motion (bounded to one second).
    lat, lon = offset(lat, lon, heading, speed/3.6 * (now-stamp))
    fresh_sensor = self.sensor_last is not None and 0 <= now-self.sensor_last < .3
    known = nav_distance is not None and math.isfinite(nav_distance) and 0 < nav_distance < 250
    if known:
      blat, blon = offset(lat, lon, heading, nav_distance)
      r = self._find(blat, blon, heading)
      if r is None and nav_distance < 100:
        self._record(blat, blon, heading, True)
    nearest, nearest_d = None, 251
    for r in self.records:
      if not direction_matches(heading, r['heading']):
        continue
      d, cross = relative(lat, lon, heading, r)
      # A cached navigation point alone is not evidence of a physical bump.
      # Keep those records for matching/learning, but require live navigation or
      # independent repeated physical/manual evidence before applying a cap.
      nav_match = known and abs(d-nav_distance) <= 15 and abs(cross) <= 6
      independent = (r['confirmed'] and r.get('physical_passes',0) >= 2 and
                     r.get('clear_passes',0) < 2)
      lane_match = abs(cross) <= (6 if nav_match else 2.5)
      if (nav_match or independent) and lane_match and -12 <= d < nearest_d and now-self.cooldowns.get(id(r), -100) > 60:
        nearest, nearest_d = r, d
    # Unknown impacts are candidates only; two independent passes confirm them.
    recent = [(t, a) for t, a in self.samples if now-.6 <= t <= now]
    if self.pending is None and nearest is None and fresh_sensor and speed >= 10:
      peaks = [(t, a) for t, a in recent if a >= UNKNOWN_PEAK]
      if len(peaks) >= 2:
        impact_t, _ = max(peaks, key=lambda x: x[1])
        ilat, ilon = offset(lat, lon, heading, -speed/3.6*(now-impact_t))
        r = self._record(ilat, ilon, heading, False)
        if now-self.cooldowns.get(id(r), -100) > 60:
          self.finish_pass(r, max(a for _, a in recent), len(peaks), len(recent), speed,
                           now < self.manual_until, False, now)
          self.cooldowns[id(r)] = now
          self._notify(now, '노면 충격 저장')
    if self.pending is None and nearest is not None and 0 < nearest_d <= 35:
      self.pending = dict(record=nearest, start=now, manual=now < self.manual_until,
                          eligible=eligible, crossing=None, speed=speed, valid=True,
                          override_seconds=0., override_eligible=override_eligible,
                          brake_override=False, last_tick=now)
    if self.pending is not None:
      p = self.pending
      d, cross = relative(lat, lon, heading, p['record'])
      p['manual'] |= now < self.manual_until
      p['eligible'] &= eligible
      p['valid'] &= fresh_sensor
      # KYD: Only pedals near the crossing count as a request to change this target.
      during_crossing = -5 <= d <= 35 and (p['crossing'] is None or now - p['crossing'] <= .5)
      if during_crossing:
        # KYD: a brake in this encounter vetoes acceleration, even with both pedals down.
        p['override_eligible'] &= override_eligible and not brake_pressed
        if gas_pressed and d > 0. and p['crossing'] is None:
          p['override_seconds'] += max(0., min(.1, now-p['last_tick']))
        if brake_pressed and brake_learning_eligible and not gas_pressed:
          p['brake_override'] = True
      p['last_tick'] = now
      if abs(cross) > 8 or not direction_matches(heading, p['record']['heading']) or now-p['start'] > 25:
        self.pending = None
      else:
        if d <= 0 and p['crossing'] is None:
          p['crossing'], p['speed'] = now, speed
        waiting_for_sensor = passage_active and not p.get('sensor_crossing') and now - p['start'] < 10.
        if p['crossing'] is not None and now-p['crossing'] >= 1.2 and d < -5 and not waiting_for_sensor:
          window = [(t, a) for t, a in self.samples if p['crossing']-.8 <= t <= p['crossing']+1.2]
          # Reject long holes, low rate and truncated recordings; never infer smoothness from silence.
          coverage = (len(window) >= 15 and window[-1][0]-window[0][0] >= 1.5 and
                      max((b[0]-a[0] for a, b in zip(window, window[1:])), default=1) <= .1)
          if p['valid'] and coverage:
            # Fall back to the first sustained pulse near the mapped crossing.
            # Smooth passes may have no detectable axle pulse at all.
            edge = p.get('front_time')
            if edge is None:
              pulses = [t for t, a in window if abs(t-p['crossing']) <= .5 and a >= SMOOTH_PEAK]
              edge = next((a for a, b in zip(pulses, pulses[1:]) if b-a <= .05), p['crossing'])
            profile = self.front_profile(edge, p['speed'])
            self.finish_pass(p['record'], max(a for _, a in window), sum(a >= ROUGH_PEAK for _, a in window),
                             len(window), p['speed'], p['manual'], p['eligible'], now,
                             p['override_seconds'], p['override_eligible'] and
                             (road_limit is None or 0 < p['speed'] <= road_limit),
                             brake_override=p['brake_override'], road_limit=road_limit, front=profile)
          self.cooldowns[id(p['record'])] = now
          self.pending = None
    # Keep the corrected point briefly if navigation clears its original map anchor.
    continued = False
    if nearest is None and not known and self.pending is not None and passage_active:
      pending_record = self.pending['record']
      continued = bool(pending_record.get('position_corrected') and abs(cross) <= 3. and -5. <= d <= 15.)
      if continued:
        nearest, nearest_d = pending_record, d
    if nearest is not None and nearest['confirmed'] and nearest_d >= -8:
      live_match = continued or (known and abs(nearest_d-nav_distance)<=15)
      suspended = nearest.get('clear_passes',0)>=2
      if suspended and not live_match:
        return None
      # Retirement suppresses standalone local caps, not the learned target of
      # a bump that navigation still reports. Otherwise smooth passes reset its
      # applied target to base and can never progress from 35 to 40 km/h.
      target = min(nearest['target'], self.base + self.raise_limit, nearest['manual_cap'], MAX_LEARNED_SPEED)
      # A saved higher target must not override a lower limit on a later visit.
      if target > self.base and road_limit is not None and math.isfinite(road_limit) and road_limit > 0:
        target = min(target, road_limit)
      notify = nearest.get('impact_learned', False) or abs(target - self.base) >= 0.5
      if notify and 0 < nearest_d < 120 and now-self.sound_last >= 15 and getattr(self, '_announced', None) != id(nearest):
        self.sound_seq += 1
        self.sound_last = now
        # One sound per encounter, independently of passing/learning success.
        self._announced = id(nearest)
      return dict(target=target, distance=nearest_d,
                  source='navigation' if live_match else 'physical_memory',
                  record_lat=nearest['lat'],record_lon=nearest['lon'],
                  position_corrected=bool(nearest.get('position_corrected', False)),
                  physical_passes=nearest.get('physical_passes',0),
                  clear_passes=nearest.get('clear_passes',0))
    self._announced = None
    return None


class BumpPassage:
  """Release on the first sustained impact; keep full passage evidence for learning."""
  def __init__(self):
    self.last_time = None
    self.odometer = 0.0
    self.motion = deque(maxlen=120)
    self.candidate = None
    self.passed = None
    self.released = None
    self.event = None
    self.release_event = None

  def _motion_at(self, stamp):
    for a, b in zip(self.motion, list(self.motion)[1:]):
      if a[0] <= stamp <= b[0]:
        fraction = (stamp-a[0])/max(.001, b[0]-a[0])
        return tuple(x + (y-x)*fraction for x, y in zip(a[1:], b[1:]))
    return None

  def matches(self, now, point):
    return self._matches(now, point, self.released) or self._matches(now, point, self.passed)

  def _matches(self, now, point, p):
    if p is None or point is None or not 0 <= now-p['time'] <= 8.:
      return False
    if self.odometer-p['odometer'] > 30.:
      return False
    if not direction_matches(point[2], p['heading']):
      return False
    anchors = [(p['lat'], p['lon'])]
    if p.get('map_point') is not None:
      anchors.append(p['map_point'])
    return any(math.hypot(*relative(*point, dict(lat=lat, lon=lon))) < 6. for lat, lon in anchors)

  def update(self, now, speed, distance, position, samples, sensor_last, enabled=True, pitch=None, map_distance=None):
    self.event = None
    self.release_event = None
    valid = (enabled and math.isfinite(now) and math.isfinite(speed) and 8. <= speed <= MAX_BUMP_SPEED and
             position is not None and 0 <= now-position[0] <= 1. and
             sensor_last is not None and 0 <= now-sensor_last < .2)
    dt = now-self.last_time if self.last_time is not None else .1
    self.last_time = now
    if not valid or not 0 < dt <= .25:
      self.candidate = self.passed = self.released = None
      self.motion.clear()
      return False
    self.odometer += speed/3.6*dt
    self.motion.append((now, self.odometer, speed))
    _, lat, lon, heading = position
    lat, lon = offset(lat, lon, heading, speed/3.6*(now-position[0]))
    c = self.candidate
    live_distance = distance is not None and math.isfinite(distance) and -16. < distance < 100.
    if not live_distance:
      if c is None or now-c['start'] > 6.:
        self.candidate = None
        return False
      # Navigation may drop to zero between the front and rear axle pulses.
      distance = c['distance'] - (self.odometer-c['distance_odometer'])
    point = (*offset(lat, lon, heading, distance), heading)
    if c is not None:
      along, cross = relative(point[0], point[1], heading, dict(lat=c['lat'], lon=c['lon']))
      jump = live_distance and distance-c['distance']+(self.odometer-c['distance_odometer']) > 4.
      if jump or live_distance and math.hypot(along, cross) > 6. or not direction_matches(heading, c['heading']):
        self.candidate = self.passed = self.released = None
        c = None
      else:
        c['distance'], c['distance_odometer'] = distance, self.odometer
    if self._matches(now, point, self.passed):
      return True
    if self.passed is not None:
      self.passed = None
    if self.released is not None and not self._matches(now, point, self.released):
      self.released = None
    if distance < -16. or (c is None and not 0 < distance <= 12.) or (c is not None and now-c['start'] > 6.):
      self.candidate = None
      return False
    if c is None:
      c = dict(lat=point[0], lon=point[1], heading=heading, distance=distance,
               start=now, cursor=sensor_last, bursts=[], high=None, last_activity=now,
               distance_odometer=self.odometer, map_point=None)
      self.candidate = c
    if live_distance and map_distance is not None and math.isfinite(map_distance) and abs(map_distance-distance) <= 15.:
      c['map_point'] = offset(lat, lon, heading, map_distance)
    fresh = [(t, a) for t, a in samples if c['cursor'] < t <= now]
    if fresh and (fresh[0][0]-c['cursor'] > .1 or any(b[0]-a[0] > .1 for a, b in zip(fresh, fresh[1:]))):
      self.candidate = None
      return False
    for stamp, amplitude in fresh:
      c['cursor'] = stamp
      if amplitude >= .7:
        c['last_activity'] = stamp
      if amplitude >= 1.5:
        burst = c['high']
        if burst is None or stamp-burst['last'] > .12:
          burst = dict(first=stamp, last=stamp, count=0, peak=0., peak_time=stamp)
          c['bursts'].append(burst);c['bursts'] = c['bursts'][-12:];c['high'] = burst
        burst['last'] = stamp;burst['count'] += 1
        if amplitude > burst['peak']:
          burst['peak'], burst['peak_time'] = amplitude, stamp
    bursts = [b for b in c['bursts'] if b['count'] >= 3 and b['last']-b['first'] >= .02]
    # Lift only this known bump's cap at the first sustained pulse. Do not
    # synthesize a learning event until axle spacing and quiet checks pass.
    # Pitch is from calibrated carControl orientation/rate (radians, rad/s).
    # Require a rising nose plus contemporaneous vertical movement, not pitch
    # alone: throttle squat, brake release and steady hills are not passages.
    history = c.setdefault('pitch', [])
    pitch_valid = (pitch is not None and len(pitch) == 4 and
                   all(math.isfinite(v) for v in pitch) and 0 <= now-pitch[0] < .2)
    if not pitch_valid:
      history.clear()
    elif not history or pitch[0] > history[-1][0]:
      if history and pitch[0]-history[-1][0] > .15:
        history.clear()
      history.append(tuple(pitch))
      history[:] = [p for p in history[-8:] if 0 <= now-p[0] <= .35]
    vertical = [(t, a) for t, a in samples if 0 <= now-t <= .12 and a >= .45]
    front_lift = (pitch_valid and len(history) >= 3 and
                  .15 <= history[-1][0]-history[0][0] <= .35 and
                  history[-1][1]-history[0][1] >= .0035 and
                  min(p[2] for p in history[-2:]) >= .025 and
                  max(abs(p[3]) for p in history) <= 1.2 and
                  max(p[3] for p in history) <= .6 and
                  max(p[3] for p in history)-min(p[3] for p in history) <= .5 and
                  len(vertical) >= 2 and vertical[-1][0]-vertical[0][0] >= .01)
    if (bursts or front_lift) and self.released is None:
      self.released = dict(lat=c['lat'], lon=c['lon'], heading=heading, time=now,
                           odometer=self.odometer, map_point=c['map_point'])
      self.release_event = dict(reason='vertical_impact' if bursts else 'front_lift',
                                speed=speed, remaining=distance,
                                pitch_rise=history[-1][1]-history[0][1] if front_lift else 0.,
                                vertical_peak=max((a for _, a in vertical), default=0.))
    timed = [(burst, self._motion_at(burst['peak_time'])) for burst in bursts]
    pair = next(((front, rear, a[0], b[0]) for front, a in timed for rear, b in timed
                 if a is not None and b is not None and .15 < rear['peak_time']-front['peak_time'] < 2. and 2.4 <= b[0]-a[0] <= 3.8), None)
    if pair is None:
      return self.matches(now, point)
    front, rear, front_d, rear_d = pair
    quiet = max(.45, 3.0/(speed/3.6)+.15)
    if now-c['last_activity'] < quiet or self.odometer-front_d < 3.8:
      return self.matches(now, point)
    impact_time = (front['peak_time']+rear['peak_time'])/2.
    observed_d = (front_d+rear_d)/2.
    observed_lat, observed_lon = offset(lat, lon, heading, observed_d-self.odometer)
    self.passed = dict(lat=c['lat'], lon=c['lon'], heading=heading, time=now, odometer=self.odometer,
                       map_point=c['map_point'])
    _, crossing_speed = self._motion_at(impact_time)
    self.event = dict(**self.passed, observed_lat=observed_lat, observed_lon=observed_lon,
                      front_time=front['first'], impact_time=impact_time, speed=crossing_speed, remaining=distance,
                      axle_distance=rear_d-front_d, quiet_seconds=now-c['last_activity'])
    return True
