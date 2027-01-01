"""Predictive, smoothly released constraint on model curvature near an inside lane.

This does not replace the model path, change the turn direction, or change
steering authority. The caller must retain its normal curvature/safety limits.
"""
import math

import numpy as np


class LaneCurveExitGuard:
  """KYD: unwind an inside-line approach when both previews show the bend opening."""

  def __init__(self):
    self.reset()

  def reset(self):
    self._reset_inside()
    self._reset_geometry()
    self.tracking_since = None

  def _reset_inside(self):
    self.side = 0
    self.since = self.last_seen = None
    self.strength = 0.

  def _reset_geometry(self):
    self.geometry_side = 0
    self.geometry_since = self.geometry_seen = None
    self.geometry_floor = self.geometry_strength = 0.

  def _geometry_limit(self, model, side, initial, preview, action, offset, path_inside, speed, stamp, prob, std):
    if not .01 < offset < .4 or path_inside < .06 or not .002 <= initial <= .018:
      self._reset_geometry()
      return None
    # Both lines must show a bend that is opening ahead. Use its nearer curvature
    # as a floor so the correction cannot unwind more than the visible road allows.
    spacing = float(np.clip(.25*speed, 3., 6.))
    stations = np.arange(5)*spacing
    try:
      left, right = (LanePositionGuard.sample(model.laneLines[i], stations) for i in (1, 2))
    except (AttributeError, TypeError, ValueError):
      self._reset_geometry()
      return None
    center = .5*(left+right)
    widths = right-left
    slopes = (center[2:]-center[:-2])/(2.*spacing)
    near, mid, far = side*np.diff(center, n=2)/spacing**2/(1.+slopes**2)**1.5
    floor = max(near, preview, action)
    if (np.min(widths) < 2.5 or np.max(widths) > 4.2 or np.ptp(widths) > .4 or
        not .0005 < far <= mid <= near-.0005 or near-far < .0008 or near < .5*initial or
        floor >= initial-.00025):
      self._reset_geometry()
      return None

    if self.geometry_side != side or (self.geometry_seen is not None and not 0. <= stamp-self.geometry_seen <= .28):
      self._reset_geometry()
    if prob >= .60 and std < .35 and offset >= .025 and path_inside >= .075:
      if self.geometry_seen is None or stamp-self.geometry_seen > .17:
        self.geometry_since = stamp
      self.geometry_side, self.geometry_seen = side, stamp
      self.geometry_floor = floor
      elapsed = stamp-self.geometry_since
      self.geometry_strength = float(np.clip((elapsed-.06)/.16, 0., min(1., .55+(offset-.025)/.16)))
    if self.geometry_seen is None or self.geometry_strength <= 0.:
      return None
    # Briefly fade on weak paint using the last confirmed floor. Uncertain
    # observations cannot lower the floor or make the correction stronger.
    fade = float(np.clip((.28-(stamp-self.geometry_seen))/.16, 0., 1.))
    return side, max(floor, self.geometry_floor), self.geometry_strength*fade

  def _tracking_limit(self, model, plan, cs, stamp, side, initial, preview, action, offset, clearance, prob, std, camera_offset):
    # On a sustained bend the delayed curvature can miss the MPC's early
    # correction. Require the solved path itself to remain inside both the
    # lane centre and the requested path before retaining that correction.
    # Start gently on an urban through lane when both neighbouring
    # lanes are visible. Retain the original thresholds near road edges.
    early = (cs.vEgo <= 18. and getattr(model.meta, 'laneWidthLeft', 0.) > 2.2 and
             getattr(model.meta, 'laneWidthRight', 0.) > 2.2 and prob >= .90 and std <= .15)
    threshold = .05 if early else .10
    if (not getattr(plan, 'useLaneLines', False) or not 10. <= cs.vEgo <= 22. or
        not .0012 <= initial <= .0045 or not initial < preview <= initial+.0015 or
        not 0. < action <= preview+.0003 or offset <= (.05 if early else .12) or clearance >= 1.32 or
        prob < .8 or std > .20 or not (plan.lProb >= .75 and plan.rProb >= .75) or
        cs.leftBlindspot or cs.rightBlindspot):
      self.tracking_since = None
      return None
    stations = np.array([0., .3, .6])*cs.vEgo
    try:
      left, right = (LanePositionGuard.sample(model.laneLines[i], stations)+camera_offset for i in (1, 2))
      solved = LanePositionGuard.sample(plan.position, stations)
      target = LanePositionGuard.sample_path(model.position.x, plan.dPathPoints, stations)
    except (AttributeError, TypeError, ValueError):
      self.tracking_since = None
      return None
    widths = right-left
    inside = side*(solved-.5*(left+right))
    if (min(widths) < 2.55 or max(widths) > 3.6 or np.ptp(widths) > .25 or
        min(inside) <= threshold or min(side*(solved-target)) <= .12 or
        min(target-left if side > 0 else right-target) < 1.2):
      self.tracking_since = None
      return None
    if self.tracking_since is None or self.tracking_side != side or not 0. <= stamp-self.tracking_last <= .15:
      self.tracking_since = stamp
    self.tracking_side, self.tracking_last = side, stamp
    strength = min(1., (stamp-self.tracking_since-.15)/.45, (min(inside)-threshold)/(.23-threshold))
    return (side, initial, strength, .10) if strength > 0. else None

  def limit(self, model, plan, cs, stamp, *, fresh, camera_offset):
    if (not fresh or not plan.mpcSolutionValid or not 8. <= cs.vEgo <= 35. or
        cs.steeringPressed or cs.leftBlinker or cs.rightBlinker or
        str(model.meta.laneChangeState) != 'off' or str(model.meta.desire) != 'none' or
        len(plan.curvatures) <= 8 or not len(plan.dPathPoints) or
        min(len(model.laneLines), len(model.laneLineProbs), len(model.laneLineStds)) < 4 or
        not len(model.laneLines[1].y) or not len(model.laneLines[2].y)):
      self.reset()
      return None

    initial = plan.curvatures[0]
    side = 1 if initial > 0. else -1
    left = model.laneLines[1].y[0] + camera_offset
    right = model.laneLines[2].y[0] + camera_offset
    clearance = right if side > 0 else -left
    offset = -side * (left + right) / 2.
    if not all(0. <= model.laneLineProbs[i] <= 1. and 0. <= model.laneLineStds[i] for i in (1, 2)):
      self.reset()
      return None
    prob = min(model.laneLineProbs[1], model.laneLineProbs[2])
    std = max(model.laneLineStds[1], model.laneLineStds[2])
    # MPC sample 8 is 0.625 s ahead. Keep the stronger of the two turn requests.
    preview = side * plan.curvatures[8]
    action = side * model.action.desiredCurvature
    path_inside = -side * plan.dPathPoints[0]
    if (not all(math.isfinite(v) for v in (initial, preview, action, stamp, offset, clearance, path_inside, std)) or
        not (2.45 <= right-left <= 4.2 and .2 < clearance and abs(camera_offset) <= .2)):
      self.reset()
      return None

    geometry = self._geometry_limit(model, side, abs(initial), preview, action, offset, path_inside,
                                    cs.vEgo, stamp, prob, std)
    tracking = self._tracking_limit(model, plan, cs, stamp, side, abs(initial), preview, action, offset,
                                    clearance, prob, std, camera_offset)
    if (std >= .35 or clearance >= 1.35 or offset <= .10 or path_inside < .10 or
        abs(initial) < .0012 or max(preview, action) >= abs(initial)-.0003):
      self._reset_inside()
      return geometry if geometry is not None else tracking

    if side != self.side or self.last_seen is None or not 0. <= stamp-self.last_seen <= .65:
      self._reset_inside()
    if prob >= .65:
      if self.last_seen is None or stamp-self.last_seen > .12:
        self.since = stamp
      self.side, self.last_seen = side, stamp
      self.strength = min(1., (offset-.10)/.16, (stamp-self.since-.09)/.20)
    if self.last_seen is None or self.strength <= 0.:
      return geometry

    # A brief loss of paint may only fade an already confirmed correction.
    fade = min(1., (.65-(stamp-self.last_seen))/.30)
    return side, max(0., preview, action), self.strength * fade


def model_right_curve_exit(model, cs, target, previous, camera_offset, *, fresh):
  """KYD: identify a right-edge approach while the existing turn unwinds."""
  if not fresh or cs.steeringPressed or cs.leftBlinker or cs.rightBlinker:
    return False
  try:
    curvature = model.action.desiredCurvature
    edge_std = float(model.roadEdgeStds[1])
    if (not all(math.isfinite(v) for v in (cs.vEgo, curvature, target, previous, camera_offset, edge_std)) or
        not 3. <= cs.vEgo <= 12. or not .0012 <= curvature <= .018 or
        not 0. <= edge_std <= .55 or abs(camera_offset) > .2 or
        not 20 <= cs.rightLaneLine < 30 or
        str(model.meta.laneChangeState) != 'off' or str(model.meta.desire) != 'none' or
        target <= 0. or abs(target-curvature) > .00025 or previous-max(target, curvature) < .00045):
      return False

    stations = [0., 4., 8., 12.]
    edge = LanePositionGuard.sample(model.roadEdges[1], stations) + camera_offset
    path = LanePositionGuard.sample(model.position, stations)
    clearance = edge - path
    closest = float(np.min(clearance[2:]))
    # The inside edge must remain on the right and progressively converge with the model path.
    return bool(abs(path[0]) <= .3 and .65 < clearance[0] < 2.1 and
                np.min(clearance) > .5 and np.max(np.abs(np.diff(clearance))) < .35 and
                clearance[0]-closest >= .045 and closest-.4*edge_std < 1.45)
  except (AttributeError, IndexError, TypeError, ValueError):
    return False


class ModelLaneGuard:
  def __init__(self):
    self.reset()

  def reset(self):
    self.side = 0  # positive curvature/y is right
    self.accel = 0.0  # added lateral acceleration, m/s^2
    self.evidence = 0.0
    self.last_model_time = None
    self.last_boundary = None
    self.last_reliable_time = None
    self.penetration = 0.0
    self.confidence = 0.0

  def _bounded_result(self, curvature, speed):
    # Always outward, at most 25% of the model turn or 0.45 m/s^2.
    limit = min(.45, .25 * abs(curvature) * speed**2)
    magnitude = min(abs(self.accel), limit)
    self.accel = -self.side * magnitude
    return float(curvature + self.accel / speed**2)

  def _step(self, target, dt):
    # Build early and release slowly, so observation noise does not repeatedly
    # add/remove a steering impulse. The ordinary controller retains its limits.
    releasing = abs(target) < abs(self.accel)
    tau = .6 if releasing else .35
    jerk = .30 if releasing else .40
    change = (1.-math.exp(-dt/tau))*(target-self.accel)
    self.accel += float(np.clip(change, -jerk*dt, jerk*dt))
    if abs(self.accel) < 1e-5:
      self.accel = 0.

  def _release(self, curvature, speed, dt):
    # Fresh model but uncertain line/corridor: no new correction, gradual release.
    self.evidence = 0.
    self.confidence = 0.
    self._step(0., dt)
    return self._bounded_result(curvature, speed)

  def update(self, model, cs, curvature, model_time, now, *, enabled=True,
             camera_offset=.04, actuator_delay=.4):
    scalars = (curvature, model_time, now, camera_offset, actuator_delay, cs.vEgo)
    valid = (enabled and all(math.isfinite(v) for v in scalars) and
             0. <= now-model_time <= .25 and abs(camera_offset) <= .2 and
             8. <= cs.vEgo <= 35. and .0012 <= abs(curvature) <= .04 and
             not cs.steeringPressed and not cs.leftBlinker and not cs.rightBlinker)
    if not valid:
      self.reset()
      return curvature
    side = 1 if curvature > 0. else -1
    # Do not carry a right-boundary correction into a left bend (or vice versa).
    if side != self.side:
      self.reset()
      self.side = side
    if self.last_model_time == model_time:
      return self._bounded_result(curvature, cs.vEgo)
    dt = model_time-self.last_model_time if self.last_model_time is not None else .05
    if not .015 <= dt <= .12:
      self.reset()
      self.side = side
      dt = .05
    self.last_model_time = model_time
    try:
      if str(model.meta.laneChangeState) != 'off' or str(model.meta.desire) != 'none':
        self.reset()
        return curvature
      if len(model.laneLines) < 4 or len(model.laneLineProbs) < 4 or len(model.laneLineStds) < 4:
        self.reset()
        return curvature
      inside = 2 if side > 0 else 1
      probability = float(model.laneLineProbs[inside])
      std = float(model.laneLineStds[inside])
      if not (math.isfinite(probability) and math.isfinite(std)):
        self.reset()
        return curvature
      continuing = self.evidence > 0. or abs(self.accel) > 1e-4
      lane_code = getattr(cs, 'rightLaneLine' if side > 0 else 'leftLaneLine', 0)
      painted_boundary = math.isfinite(lane_code) and 10 <= lane_code < 30
      recent_reliable = (self.last_reliable_time is not None and
                         0. <= model_time-self.last_reliable_time <= .9)
      min_probability, max_std = (.55, .35) if continuing else (.65, .3)
      if painted_boundary and recent_reliable:
        # Brief weaker observations may continue a recently reliable painted
        # boundary, but cannot acquire one from low confidence alone.
        min_probability, max_std = .4, .45
      if not (min_probability <= probability <= 1. and 0. <= std < max_std):
        return self._release(curvature, cs.vEgo, dt)
      lookahead = float(np.clip(cs.vEgo * (np.clip(actuator_delay, .1, .6) + .6), 12., 24.))
      stations = [0., lookahead*.5, lookahead]
      paths = []
      for path in (model.laneLines[1], model.laneLines[2], model.position):
        x, y = np.asarray(path.x, dtype=float), np.asarray(path.y, dtype=float)
        if len(x) < 8 or len(x) != len(y) or x[0] > .5:
          self.reset()
          return curvature
        # A ramp can turn back in vehicle coordinates far beyond our horizon.
        # Validate only the first forward segment that reaches the local horizon.
        reach = np.flatnonzero(x >= lookahead)
        if not len(reach):
          return self._release(curvature, cs.vEgo, dt)
        end = int(reach[0])+1
        local_x, local_y = x[:end], y[:end]
        if (len(local_x) < 2 or not np.all(np.isfinite(local_x)) or not np.all(np.isfinite(local_y)) or
            np.any(np.diff(local_x) <= 0.)):
          self.reset()
          return curvature
        paths.append(np.interp(stations, local_x, local_y))
      left, right, predicted = paths
      left += camera_offset
      right += camera_offset
      widths = right-left
      if (np.any(widths <= 0.) or left[0] >= -.1 or right[0] <= .1 or abs(predicted[0]) > .3):
        self.reset()
        return curvature
      boundary = float(right[0] if side > 0 else left[0])
      if self.last_boundary is not None and abs(boundary-self.last_boundary) > .25 + 2.*dt:
        self.reset()
        return curvature
      # Mild width uncertainty may release a correction, but cannot introduce one.
      min_width, max_width, spread = (2.6, 4.4, .9) if continuing else (2.8, 4.2, .7)
      narrow_painted = painted_boundary and (recent_reliable or (probability >= .65 and std < .3))
      if narrow_painted:
        min_width = 2.45
      if np.any(widths < min_width) or np.any(widths > max_width) or np.ptp(widths) > spread:
        return self._release(curvature, cs.vEgo, dt)
      if probability >= .65 and std < .3:
        self.last_reliable_time = model_time
      clearances = right-predicted if side > 0 else predicted-left
      # Start before the old 1.35m center-to-line boundary, including future
      # model path points. A centered narrow corridor must remain untouched.
      ramp_weight = float(np.interp(abs(curvature), [.003, .010], [0., 1.]))
      margin = min(1.35+.20*ramp_weight, .5*float(np.min(widths))-(.08 if narrow_painted else .15))
      penetration = max(0., margin-float(np.min(clearances))-.03)
      probability_weight = float(np.interp(probability, [.55, .9], [0., 1.]))
      if painted_boundary and recent_reliable:
        probability_weight = max(probability_weight, .35*float(np.interp(probability, [.4, .65], [0., 1.])))
      confidence_std = .45 if painted_boundary and recent_reliable else .35
      confidence = min(probability_weight, float(np.interp(std, [.12, confidence_std], [1., 0.])))
    except (AttributeError, IndexError, TypeError, ValueError):
      self.reset()
      return curvature
    self.last_boundary = boundary
    self.confidence += (1.-math.exp(-dt/.3))*(confidence-self.confidence)
    self.penetration = penetration
    self.evidence = min(.5, self.evidence+dt) if penetration > .02 else 0.0
    target = 0.0
    if self.evidence >= .2:
      # A bounded pure-pursuit correction of the model target, not a scaling
      # of all steering. The model retains at least 75% of its turn curvature.
      correction_accel = 2. * min(penetration, .75) * cs.vEgo**2 / lookahead**2
      limit = min(.45, .25 * abs(curvature) * cs.vEgo**2)
      target = -side * min(correction_accel, limit) * self.confidence
    self._step(target, dt)
    return self._bounded_result(curvature, cs.vEgo)


class LanePositionGuard:
  """Model-mode left recovery before filtering; lane plans own their positioning."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.stamp = self.width_stamp = self.context_stamp = self.observed_stamp = None
    self.width = 0.
    self.confirm = self.accel = self.target = 0.
    self.boundary = None
    self.line_stamps = [None, None]
    self.error = 0.

  @staticmethod
  def sample(path, stations):
    return LanePositionGuard.sample_path(path.x, path.y, stations)

  @staticmethod
  def sample_path(x, y, stations):
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    reach = np.flatnonzero(x >= stations[-1])
    if len(x) < 8 or len(x) != len(y) or not len(reach) or x[0] > .5:
      raise ValueError('incomplete local path')
    end = int(reach[0])+1
    x, y = x[:end], y[:end]
    if not np.all(np.isfinite(x)) or not np.all(np.isfinite(y)) or np.any(np.diff(x) <= 0.):
      raise ValueError('invalid local path')
    return np.interp(stations, x, y)

  def result(self, curvature, guarded, speed):
    # The existing inside-boundary guard wins for material rightward
    # correction. Two leftward corrections use the stronger one, never their sum.
    if (guarded-curvature)*speed**2 > .02:
      return guarded
    limit = min(.3, .2*abs(curvature)*speed**2) if abs(curvature) > .001 else .15
    correction = max(-limit, min(0., self.accel))
    return min(guarded, curvature+correction/speed**2)

  def update(self, model, cs, curvature, guarded, stamp, now, *,
             preference, camera_offset=.01, actuator_delay=.4, enabled=True):
    values = (curvature, guarded, stamp, now, preference, camera_offset, actuator_delay, cs.vEgo)
    try:
      finite = all(math.isfinite(v) for v in values)
    except TypeError:
      finite = False
    if (not enabled or not finite or
        not 0. <= now-stamp <= .2 or not 8. <= cs.vEgo <= 30. or
        not -.30 <= preference < -.005 or abs(camera_offset) > .2 or
        abs(curvature) > .04 or cs.steeringPressed or cs.leftBlinker or cs.rightBlinker):
      self.reset()
      return guarded
    if self.stamp == stamp:
      return self.result(curvature, guarded, cs.vEgo)
    dt = stamp-self.stamp if self.stamp is not None else .05
    if not .015 <= dt <= .15:
      self.reset()
      dt = .05
    self.stamp = stamp
    target = None
    try:
      if str(model.meta.laneChangeState) != 'off' or str(model.meta.desire) != 'none':
        self.reset()
        return guarded
      probs = np.asarray(model.laneLineProbs, dtype=float)
      stds = np.asarray(model.laneLineStds, dtype=float)
      if len(probs) < 4 or len(stds) < 4 or not np.all(np.isfinite([*probs, *stds])):
        raise ValueError('invalid lane confidence')
      # Confirm leftmost/middle context; a clear rightmost lane retains its own
      # rightward profile. Missing context can bridge only a short observation dip.
      wl, wr = float(model.meta.laneWidthLeft), float(model.meta.laneWidthRight)
      if not math.isfinite(wl) or not math.isfinite(wr):
        raise ValueError('invalid adjacent width')
      left_context = (wl < 1.8 and wr > 2. and probs[0] < .2)
      middle_context = wl > 2.2 and wr > 2.2 and min(probs[0], probs[3]) > .3
      right_context = wr < 1.8 and wl > 2.2 and probs[3] < .2 and probs[0] > .3
      single_context = (wl < 1.8 and wr < 1.8 and max(probs[0],probs[3]) < .2 and
                        20 <= getattr(cs,'leftLaneLine',0) < 30)
      if right_context or single_context:
        self.reset()
        return guarded
      lookahead = float(np.clip(cs.vEgo*(np.clip(actuator_delay,.1,.6)+.6),12.,24.))
      stations = [0., lookahead*.5, lookahead]
      left = self.sample(model.laneLines[1], stations)+camera_offset
      right = self.sample(model.laneLines[2], stations)+camera_offset
      predicted = self.sample(model.position, stations)
      widths = right-left
      if (left[0] >= -.3 or right[0] <= .3 or abs(predicted[0]) > .3 or
          np.any(widths < 2.6) or np.any(widths > 4.3) or np.ptp(widths) > .6):
        raise ValueError('invalid lane corridor')
      left_edge_lower = None
      edge_context = False
      # KYD: A verified left road edge can establish leftmost context when
      # the adjacent-width estimate is inconclusive.
      edge_stds = getattr(model, 'roadEdgeStds', ())
      if len(edge_stds) >= 2 and 0. <= edge_stds[0] < .45:
        edge = self.sample(model.roadEdges[0], stations)+camera_offset
        edge_gap = left-edge
        if np.all((edge_gap >= -.15) & (edge_gap <= 1.2)):
          left_edge_lower = edge + 1.25 + .4*edge_stds[0]
          edge_context = (np.all(edge_gap >= 0.) and wl < 2.2 and wr > 2.2 and
                          probs[0] < .2 and probs[3] > .3 and abs(curvature) < .005)
      if left_context or middle_context:
        self.context_stamp = stamp
      context = edge_context or (self.context_stamp is not None and 0. <= stamp-self.context_stamp <= 1.5)
      reliable = [probs[i] >= .65 and 0. <= stds[i] < .3 for i in (1,2)]
      for j, good in enumerate(reliable):
        if good:
          self.line_stamps[j] = stamp
      if all(reliable):
        self.width = float(np.median(widths))
        self.width_stamp = stamp
      width_recent = self.width_stamp is not None and 0. <= stamp-self.width_stamp <= 5.
      supported = list(reliable)
      for j, i in enumerate((1,2)):
        painted = 10 <= getattr(cs,'leftLaneLine' if i == 1 else 'rightLaneLine',0) < 30
        recent = self.line_stamps[j] is not None and 0. <= stamp-self.line_stamps[j] <= .75
        supported[j] |= painted and recent and probs[i] >= .5 and 0. <= stds[i] < .45
      source = 1 if supported[0] else 2 if supported[1] and width_recent else 0
      if context and width_recent and source:
        boundary = float(left[0] if source == 1 else right[0])
        # Boundary changes in vehicle coordinates must remain physically plausible.
        if self.boundary is not None and self.boundary[0] == source and abs(boundary-self.boundary[1]) > .2+2.*dt:
          raise ValueError('jumping boundary')
        self.boundary = (source,boundary)
        wanted = (left+self.width*.5 if source == 1 else right-self.width*.5)
        curve_preference = max(-.08, preference)
        if not left_context or curvature > 0.:
          curve_preference *= float(np.interp(abs(curvature), [.0015, .0035], [1., 0.]))
        wanted += curve_preference
        # Both observed boundaries can veto a correction even when only one is
        # reliable enough to establish the reference. Keep 1.25 m plus uncertainty.
        low = left+1.25+.25*np.clip(stds[1],0.,1.)
        high = right-1.25-.25*np.clip(stds[2],0.,1.)
        if left_edge_lower is not None:
          low = np.maximum(low, left_edge_lower)
          if getattr(cs, 'leftBlindspot', False) or np.min(predicted-low) <= .08:
            raise ValueError('insufficient left road-edge clearance')
        if np.any(low > high):
          raise ValueError('no room for recovery')
        wanted = np.clip(wanted,low,high)
        # Current displacement and preview path both contribute; never apply a
        # leftward preference when the car is already close to its left boundary.
        error = min(float(wanted[0]),float(np.percentile(wanted-predicted,25)))
        self.error = error
        safe_left = float(np.min(predicted-low))
        self.confirm = min(1.,self.confirm+dt) if error < -.04 and safe_left > .08 else 0.
        confidence = min(float(np.interp(probs[source],[.65,.9],[.35,1.])),
                         float(np.interp(stds[source],[.12,.45],[1.,.2])))
        # After a brief loss of lane mode, freshly corroborated straight
        # geometry can start a small recovery before the full confirmation.
        early_straight = (middle_context and min(probs[1], probs[2]) >= .85 and
                          max(stds[1], stds[2]) < .2 and abs(curvature) <= .0015 and
                          (left[0]+right[0])*.5 < -.25 and safe_left > .15)
        limit = .3 if self.confirm >= .4 else .08 if early_straight and self.confirm >= .2 else 0.
        demand = 2.*float(np.clip(-error-.03, 0., .35))*cs.vEgo**2/lookahead**2
        target = -min(limit,demand)*confidence
        self.observed_stamp = stamp
      else:
        recent = self.observed_stamp is not None and 0. <= stamp-self.observed_stamp <= .35
        if not recent:
          self.confirm = 0.
    except (AttributeError, IndexError, TypeError, ValueError):
      # A bad local observation cannot retain a command. It need not erase a
      # separately confirmed lane width, which still expires after five seconds.
      self.confirm = self.accel = self.target = 0.
      self.observed_stamp = self.boundary = None
      return guarded
    if (guarded-curvature)*cs.vEgo**2 > .02:
      target = 0.
    if target is None:
      # Do not increase a correction on weak data. Bridge at most 0.35 s, then
      # unwind instead of treating an uncertain line as a steering reference.
      recent = self.observed_stamp is not None and 0. <= stamp-self.observed_stamp <= .35
      target = self.accel if recent else 0.
    self.target = target
    change = (1.-math.exp(-dt/.4))*(target-self.accel)
    self.accel += float(np.clip(change,-.35*dt,.3*dt))
    if abs(self.accel) < 1e-5:
      self.accel = 0.
    return self.result(curvature,guarded,cs.vEgo)
