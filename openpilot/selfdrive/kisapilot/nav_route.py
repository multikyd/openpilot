"""Route projection and speed preview for the navigation service."""

import math


_EARTH_RADIUS_M = 6_371_000
_CIRCUMFERENCE_M = 40_008_000
_CURVATURE_KPH = (
  (0., 300), (1/800, 150), (1/670, 120), (1/560, 110),
  (1/440, 100), (1/360, 90), (1/265, 80), (1/190, 70),
  (1/135, 60), (1/85, 50), (1/55, 40), (1/30, 15), (1/25, 5),
)
_CURVATURE_EDGES, _SPEEDS_KPH = zip(*_CURVATURE_KPH, strict=True)


def _distance_m(start, end):
  lon, lat = start
  end_lon, end_lat = end
  delta_lat = math.radians(end_lat - lat)
  delta_lon = math.radians(end_lon - lon)
  chord = (math.sin(delta_lat / 2) ** 2
           + math.cos(math.radians(lat)) * math.cos(math.radians(end_lat)) * math.sin(delta_lon / 2) ** 2)
  return 2 * _EARTH_RADIUS_M * math.atan2(math.sqrt(chord), math.sqrt(1 - chord))


def _interpolate_point(start, end, fraction):
  return tuple(a + fraction * (b - a) for a, b in zip(start, end, strict=True))


def _project_on_leg(start, end, location):
  east, north = end[0] - start[0], end[1] - start[1]
  if east == north == 0:
    return start
  along = (location[0] - start[0]) * east + (location[1] - start[1]) * north
  fraction = max(0, min(1, along / (east * east + north * north)))
  return _interpolate_point(start, end, fraction)


def route_window(route, cursor, location, lookahead_m):
  # KYD: Allow the match to move back two legs and keep the first nearby local minimum.
  best_leg, origin, best_distance = -1, None, math.inf
  for leg in range(max(0, cursor - 2), len(route) - 1):
    projected = _project_on_leg(route[leg], route[leg + 1], location)
    distance = _distance_m(location, projected)
    if distance < best_distance:
      best_leg, origin, best_distance = leg, projected, distance
    elif distance > best_distance and best_distance < 10:
      break
  if origin is None:
    return [], -1, None

  previous = route[best_leg + 1]
  window = [origin, previous]
  cursor_distance = _distance_m(origin, previous)
  for endpoint in route[best_leg + 2:]:
    leg_distance = _distance_m(previous, endpoint)
    if cursor_distance + leg_distance >= lookahead_m and leg_distance > 0:
      window.append(_interpolate_point(previous, endpoint, (lookahead_m - cursor_distance) / leg_distance))
      break
    window.append(endpoint)
    cursor_distance += leg_distance
    previous = endpoint
  return window, best_leg, origin


def vehicle_coordinates(route, origin, heading_degrees):
  origin_lon, origin_lat = origin
  angle = math.radians(heading_degrees)
  heading_sin, heading_cos = math.sin(angle), math.cos(angle)
  latitude_cos = math.cos(math.radians(origin_lat))
  vehicle_path = []
  for longitude, latitude in route:
    east = (longitude - origin_lon) * _CIRCUMFERENCE_M * latitude_cos / 360
    north = (latitude - origin_lat) * _CIRCUMFERENCE_M / 360
    vehicle_path.append((east * heading_sin + north * heading_cos, east * heading_cos - north * heading_sin))
  return vehicle_path


def sample_path(points, step_m, line_factory):
  valid = []
  for point in points:
    if not isinstance(point, (tuple, list)) or len(point) != 2:
      continue
    try:
      forward, lateral = map(float, point)
    except (TypeError, ValueError):
      continue
    if math.isfinite(forward) and math.isfinite(lateral):
      valid.append((forward, lateral))
  if len(valid) < 2:
    return [], []
  if line_factory is not None and len(valid) <= 5000:
    try:
      line = line_factory(valid)
      sampled, distances = [], []
      distance = 0.
      while distance <= line.length:
        point = line.interpolate(distance)
        sampled.append((point.x, point.y))
        distances.append(distance)
        distance += step_m
      return sampled, distances
    except Exception as error:
      print(f"[nav_service] shapely resample failed: {error}")
  return valid, [i * step_m for i in range(len(valid))]


def _signed_curvature(origin, middle, end):
  first_x, first_y = middle[0] - origin[0], middle[1] - origin[1]
  second_x, second_y = end[0] - middle[0], end[1] - middle[1]
  first_length = math.sqrt(first_x ** 2 + first_y ** 2)
  second_length = math.sqrt(second_x ** 2 + second_y ** 2)
  area = first_x * second_y - first_y * second_x
  return area / (first_length * second_length * first_length) if first_length * second_length else 0


def first_curve_speed(points, step_m, road_limit_kph, decel_mps2, ego_kph, interpolate):
  speeds = []
  for start, midpoint, endpoint in zip(points[:-8], points[4:-4], points[8:], strict=True):
    curvature = abs(_signed_curvature(start, midpoint, endpoint))
    target = interpolate(curvature, _CURVATURE_EDGES, _SPEEDS_KPH)
    speeds.append(max(target, road_limit_kph) if curvature < 0.02 else target)

  # KYD: Walk the preview backward to apply the current braking limits.
  downstream_kph = speeds[-1]
  decel_kph_per_s = decel_mps2 * 3.6
  delay_balance = 0
  for limit in reversed(speeds[:-1]):
    if limit < downstream_kph:
      delay_balance = -max(0, (ego_kph - limit) / decel_kph_per_s)
    elapsed = step_m / (downstream_kph / 3.6) if downstream_kph > 0 else 0
    decel_time = min(elapsed, max(0, elapsed + delay_balance))
    downstream_kph = min(limit, downstream_kph + decel_kph_per_s * decel_time)
    delay_balance += min(2.0, elapsed)
  return downstream_kph
