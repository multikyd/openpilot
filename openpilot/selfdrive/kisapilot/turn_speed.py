"""KYD: geometry-based approach speed for a single navigation maneuver."""
import math

from openpilot.selfdrive.modeld.constants import ModelConstants


def turn_factor(value):
  if value is None or not math.isfinite(value):
    return 1.
  return 0. if value == 0. else min(2.0, max(.8, value))


def lane_numbers(payload):
  # Accept one-based lane indices only. A recommended lane is not the vehicle's lane.
  def number(key):
    value = payload.get(key)
    if isinstance(value, str) and value.isascii() and value.isdecimal() and len(value) <= 2:
      value = int(value)
    return value if type(value) is int and 1 <= value <= 12 else 0

  count = number('nLaneCount')
  current = number('currentLane')
  return count, current if current <= count else 0


def reserved_lane_hint(source, payload, current):
  # KYD: a camera notice can veto a recommendation, never authorize a lane change.
  if current > 2:
    return False
  for code, description in (('nSdiType', 'szSdiDescr'), ('nSdiPlusType', 'szSdiPlusDescr')):
    kind = payload.get(code)
    text = ''.join(str(payload.get(description, '')).split())
    if (source == 'tmap' and kind in (9, '9')) or '\ubc84\uc2a4\uc804\uc6a9' in text:
      return True
  return False


def turn_geometry(sm, now, distance, speed, left):
  def fresh(name):
    return sm.valid[name] and 0. <= now-sm.recv_time[name] < .25

  lane_width = 0.
  if fresh('lateralPlan'):
    plan = sm['lateralPlan']
    if min(plan.lProb, plan.rProb) >= .65 and 2.3 <= plan.laneWidth <= 4.5:
      lane_width = plan.laneWidth

  # Sample only the approach to this junction, not a bend farther down the route.
  curvature = 0.
  gentle = False
  if 0. < distance <= max(12., speed*3.) and fresh('modelV2'):
    model = sm['modelV2']
    yaw, velocity = model.orientationRate.z, model.velocity.x
    if len(yaw) == len(velocity) == ModelConstants.IDX_N:
      samples = []
      for t, rate, v in zip(ModelConstants.T_IDXS, yaw, velocity, strict=True):
        if .4 <= t <= 3. and t*speed >= distance-8. and math.isfinite(rate) and 3. <= v <= 50.:
          samples.append(rate/v)
      if len(samples) >= 2:
        curvature = max(map(abs, samples))
        gentle = left and -.018 <= min(samples) and max(samples) <= -.003

  if 0. < distance <= 20. and fresh('controlsState') and fresh('carState'):
    measured = sm['controlsState'].curvature
    if abs(sm['carState'].steeringAngleDeg) >= 20. and math.isfinite(measured):
      curvature = max(curvature, abs(measured))
  return lane_width, curvature, gentle


def turn_target(code, factor, *, lanes=0, current=0, road_width=0., lane_width=0.,
                curvature=0., gentle=False, road_limit=0.):
  if factor == 0.:
    return 0.
  left = code in (12, 16)
  sharp = code in (16, 19)
  # KYD: lane count describes the approach. A narrow exit overrides a wide approach.
  ratio = 1.
  if lanes == 1:
    ratio = .85
  elif lanes == 2:
    ratio = .95
  elif lanes >= 3 and left and not sharp and gentle and road_width >= 9. and lane_width >= 3.:
    ratio = 1.10 if lanes == 3 else 1.20
  if (0. < road_width < 7.) or (0. < lane_width < 2.9):
    ratio = min(ratio, .85)
  if not left and current == lanes and lanes > 0:
    ratio *= .9
  if sharp:
    ratio *= .8
  reference = 30. if left else 25.
  target = reference * ratio
  if curvature > 0.:
    # Scale the comfort target while keeping an independent lateral acceleration ceiling.
    target = min(target, 3.6 * math.sqrt(1.5/curvature))
    target = min(target * factor, 3.6 * math.sqrt(1.7/curvature))
  else:
    target *= factor
  if road_limit > 0.:
    target = min(target, road_limit)
  return target


class TurnSpeed:
  def __init__(self):
    self.reset()

  def reset(self):
    self.last = None
    self.lanes = self.current = 0

  def update(self, sm, now, code, distance, speed, factor, road_width, road_limit, fresh):
    width, curvature, gentle = turn_geometry(sm, now, distance, speed, code in (12, 16))
    target = turn_target(code, factor, lanes=self.lanes if fresh else 0, current=self.current if fresh else 0,
                         road_width=road_width if fresh else 0., lane_width=width, curvature=curvature,
                         gentle=gentle, road_limit=road_limit)
    if fresh and 0. < distance and 0. < road_limit <= 30.:
      # Reserve speed for the junction on a low-speed road even before curvature is visible.
      target = min(target, 25. if code in (12, 16) else 20.)
    # Limit recovery when lane data flickers or the bend disappears from the preview.
    if self.last is not None and target > 0.:
      stamp, previous_code, previous_distance, previous_target = self.last
      if code == previous_code and 0. <= now-stamp <= .5 and distance-previous_distance < 25.:
        target = min(target, previous_target + 2.*(now-stamp))
    self.last = (now, code, distance, target) if target > 0. else None
    return target
