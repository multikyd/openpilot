"""KYD: a one-way cruise ceiling from a matched phone route. All speeds here are m/s."""
import math

import numpy as np


def curve_limit(path, model, speed, factor, floor, decel, junction):
  """Check the visible approach, then work backwards from sustained bends up to 450 m."""
  if len(path) < 5 or not all(map(math.isfinite, (speed, factor, floor, decel))) or not 3. <= speed <= 55.:
    return 0.
  points = np.asarray(path)
  distance = points[:, 2]
  end = min(distance[-1], 450., junction - 15. if junction > 0. else 450.)
  if end < 45. or not np.isfinite(points).all() or np.any(np.diff(distance) <= 0.):
    return 0.

  # Compare vehicle-frame paths by arc length. Phone heading and model y are positive right.
  x, y = model.position.x, model.position.y
  if len(x) != len(y) or len(x) < 5:
    return 0.
  vision = np.column_stack((x, y))
  if not np.isfinite(vision).all():
    return 0.
  vision -= vision[0].copy()
  along = np.r_[0., np.cumsum(np.linalg.norm(np.diff(vision, axis=0), axis=1))]
  if along[-1] < 25.:
    return 0.
  samples = np.arange(0., end + 1e-6, 5.)
  xy = np.column_stack([np.interp(samples, distance, p) for p in points[:, :2].T])
  check = samples[:1 + int(min(45., along[-1], end) // 5)]
  camera = np.column_stack([np.interp(check, along, p) for p in vision.T])
  if xy[2, 0] < 9.4 or np.any(np.linalg.norm(camera - xy[:len(check)], axis=1) > 1.8 + .07 * check):
    return 0.

  # A discontinuity, an isolated corner or a turn across an intersection is not a road arc.
  steps = np.diff(xy, axis=0)
  angles = np.unwrap(np.arctan2(steps[:, 1], steps[:, 0]))
  breaks = np.flatnonzero(np.abs(np.diff(angles)) > .40)
  if len(breaks):
    xy = xy[:breaks[0]+2]
  if len(xy) < 9:
    return 0.
  a, b = xy[2:-2] - xy[:-4], xy[4:] - xy[2:-2]
  denom = np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1) * np.linalg.norm(a+b, axis=1)
  k = 2. * (a[:, 0]*b[:, 1] - a[:, 1]*b[:, 0]) / np.maximum(denom, 1e-6)
  # Require consistent curvature on both sides of a 20 m span, rejecting isolated map noise.
  windows = np.lib.stride_tricks.sliding_window_view(k, 5)
  magnitude = np.abs(windows)
  sustained = ((np.min(windows, axis=1) > 0.) | (np.max(windows, axis=1) < 0.)) & (
    magnitude.min(axis=1) >= .18 * magnitude.max(axis=1))
  curvature = np.median(magnitude, axis=1)
  valid = sustained & (curvature >= 1/900.) & (curvature <= 1/14.)
  if not valid.any():
    return 0.
  # Reserve approach time for the planner and the actuator. Include every bend, not just the nearest.
  entry = np.maximum(0., samples[4:4+len(valid)][valid] - 15. - speed * 1.6)
  corner = np.maximum(floor, np.sqrt(1.9 / curvature[valid]) * factor)
  braking = min(1.25, max(.6, decel))
  return float(np.sqrt(np.min(corner**2 + 2. * braking * entry)))


def route_target(sm, nav, preview, now, gps_stamp, mode, factor, floor_kph, decel):
  if (mode not in (2, 3, 4) or not nav.naviConnected or nav.naviSource not in ('naver-map', 'tmap') or
      not 0. <= now - gps_stamp <= 1.5 or preview.error_m > 8. or
      not all(sm.valid[key] and sm.alive[key] and 0. <= now-sm.recv_time[key] < .3 for key in ('carState', 'modelV2'))):
    return 0.
  # A signed turn is already handled by the TBT planner. Do not anticipate bends beyond that junction.
  junction = nav.xDistToTurn if nav.xTurnInfo in (1, 2, 5, 7, 8) else -1
  if junction == 0:
    return 0.
  return curve_limit(preview.geometry, sm['modelV2'], sm['carState'].vEgo, factor, floor_kph/3.6, decel, junction)


class RouteCeiling:
  def __init__(self):
    self.reset()

  def reset(self):
    self.source = ''
    self.confirm = 0.
    self.limit = None
    self.rate = 0.
    self.releasing = 0.
    self.first_frame = None

  def update(self, sm, cruise_kph, now, dt):
    nav, cs = sm['kisaNavigation'], sm['carState']
    if (not sm['carControl'].longActive or not cs.canValid or cs.gasPressed or cs.brakePressed or
        not 3. <= cs.vEgo <= 55. or not 0. < cruise_kph < 250.):
      self.reset()
      return cruise_kph
    frame = sm.logMonoTime['kisaNavigation']
    fresh = sm.valid['kisaNavigation'] and sm.alive['kisaNavigation'] and 0 <= int(now * 1e9) - frame < 350_000_000
    target = nav.routeCurveSpeed if fresh and nav.naviConnected else 0.
    if fresh and nav.naviSource in ('naver-map', 'tmap') and nav.naviSource != self.source:
      self.reset()
      self.source = nav.naviSource
    valid = self.source in ('naver-map', 'tmap') and 0. < target <= 55.
    if not valid:
      self.confirm = 0.
      self.first_frame = None
      if self.limit is None:
        return cruise_kph
      # Drop stale braking requests immediately, without a sudden jump to the full set speed.
      self.rate = 0.
      self.releasing += dt
      self.limit = max(self.limit, cs.vEgo) + .8 * dt
      if self.releasing >= 1.5:
        self.reset()
        return cruise_kph
    else:
      self.releasing = 0.
      self.confirm += dt
      if self.first_frame is None:
        self.first_frame = frame
      if (self.confirm < .25 or frame <= self.first_frame) and self.limit is None:
        return cruise_kph
      if self.limit is None:
        self.limit = max(target, cs.vEgo)
      # Limit how fast the supplemental target can fall or recover between consecutive curves.
      self.rate = min(1.6, self.rate + 1.2 * dt) if target < self.limit else 0.
      self.limit = min(self.limit + .7 * dt, max(target, self.limit - self.rate * dt))
    ratio = cs.vCluRatio if .5 < cs.vCluRatio <= 1.2 else 1.
    return min(cruise_kph, self.limit * 3.6 / ratio)
