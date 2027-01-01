import time
import numpy as np
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.single_lane_reference import SingleLaneReference
from openpilot.selfdrive.controls.lib.narrow_road_bias import NarrowRoadBias, LaneBoundaryGuard, LaneCenterRecovery

TRAJECTORY_SIZE = 33
# positive numbers go right
CAMERA_OFFSET = 0.04 #0.08
PATH_OFFSET = CAMERA_OFFSET - 0.04
LANE_CAMERA_PROFILES = {'left': .00, 'left_open': .01, 'middle': .01, 'right': .04, 'single': .03, 'unknown': .01}
LEFT_EDGE_CURVE_PREFERENCE = .04
RIGHT_EDGE_PREFERENCE = .05
OPPOSITE_EDGE_CURVE_REDUCTION = .02
LEFT_STRAIGHT_PREFERENCE_SCALE = .6
LEFT_STRAIGHT_PREFERENCE_LIMIT = .038
LEFT_STRAIGHT_EDGE_EXTRA = .01


def align_lane_center(path_t, path_x, lane_t, lane_x, center):
  # Lane timestamps saturate at the prediction horizon. np.interp at a
  # repeated final timestamp would select the farthest lane sample (192 m),
  # even if the vehicle is predicted to stop just a few metres ahead.
  if len(lane_t) < 2 or lane_t[-2] < lane_t[-1]:
    return np.interp(path_t, lane_t, center)

  end = max(1, np.searchsorted(lane_t, lane_t[-1]))
  aligned = np.interp(path_t, lane_t[:end], center[:end])
  tail = path_t > lane_t[end - 1]
  if np.all(np.isfinite(lane_x)) and np.all(np.diff(lane_x) > 0):
    aligned[tail] = np.interp(path_x[tail], lane_x, center)
  return aligned


class LanePlanner:
  def __init__(self):
    self.params = Params()

    # Each model channel keeps its own buffer while the next frame is unavailable.
    self.ll_t, self.ll_x, self.lll_y, self.rll_y, self.le_y, self.re_y = (
      np.zeros(TRAJECTORY_SIZE) for _ in range(6)
    )
    initial_width = 3.2
    self.lane_width = self.lane_width_last = initial_width
    self.lane_width_estimate = FirstOrderFilter(initial_width, 3.0, DT_MDL)
    self.lane_change_multiplier = 1
    self.lll_prob = self.rll_prob = self.d_prob = 0.
    self.lll_std = self.rll_std = 0.
    self.l_lane_change_prob = self.r_lane_change_prob = 0.

    # KYD: Keep independent width filters for the left and right neighboring lanes.
    self.lane_width_left = self.lane_width_right = 0.0
    self._neighbor_width_filters = tuple(FirstOrderFilter(1.0, 1.0, DT_MDL) for _ in range(2))
    self._road_bias_filter = FirstOrderFilter(0.0, 2.0, DT_MDL)
    self.lane_center_offset_filtered = FirstOrderFilter(0.0, 0.8, DT_MDL)
    self.lane_center_offset = self.params.get("LaneCenterOffset", return_default=True)
    self.applied_lane_center_offset = 0.0
    self.extended_lane_offset = 0.0
    self.confirmed_left_preference = None
    self.left_tracking_gain = 0.
    self.applied_near_left_offset = 0.0
    self.lane_center_curvature = 0.0
    self.curvature = 0.0
    self.lane_position_geometry = None
    self.lane_position_class = 'unknown'
    self.lane_position_candidate = 'unknown'
    self.lane_position_confirm = 0.0
    self.lane_position_offset = 0.0
    self.lane_position_missing = 0.
    self.lane_position_camera_target = .01
    self.effective_camera_offset = CAMERA_OFFSET
    self.lane_position_ready = False
    self.narrow_right_ready = False
    self.narrow_road_model = None
    self.narrow_road_bias = NarrowRoadBias()
    self.single_lane_reference = SingleLaneReference()
    self.single_lane_highway = False
    self.boundary_guard = LaneBoundaryGuard()
    self.center_recovery = LaneCenterRecovery()
    self.straight_manual_weight = 0.
    self.straight_left_time = self.straight_left_shift = 0.
    self.yellow_neighbor_time = 0.
    self.right_neighbor_hold = 0.
    self.right_neighbor_age = float('inf')
    self.boundary_shift = 0.
    self.lane_release_delta = np.zeros(TRAJECTORY_SIZE)
    self.lane_release_remaining = 0.
    self.narrow_right_shift = 0.
    self.narrow_road_curvature = 0.

    self.debugText = ""
    self.lanefull_mode = False
    self.lane_confidence_misses = 0
    self.d_prob_count = 0
    self.lane_path_weight = 0.0
    self.right_tap_remaining = self.right_clear_time = 0.
    self.second = 0.0

    self.camera_offset = CAMERA_OFFSET
    self.path_offset = self.camera_offset - 0.04
    self.path_offset2 = 0.0
    self.road_edge_offset = 0.0
    self.timer = 0
    self.timer2 = 0
    self.total_camera_offset = self.camera_offset
    self.right_lane_to_right_edge_width = 0.0
    self.left_lane_to_left_edge_width = 0.0
    self.left_edge_offset = self.params.get("LeftEdgeOffset", return_default=True)
    self.right_edge_offset = self.params.get("RightEdgeOffset", return_default=True)

    self.adjustLaneOffset = self.params.get("LaneCurveBiasM")
    self.adjustCurveOffset = self.adjustLaneOffset #self.params.get("AdjustCurveOffset")
    # Actuator preview belongs in the curvature command, not the lane geometry.

  def parse_model(self, md):
    self.narrow_road_model = md

    self.timer += DT_MDL
    if self.timer > 2.0:
      self.timer = 0.0
      self.camera_offset = self.params.get("CameraLateralOffsetM", return_default=True)
      self.path_offset = self.camera_offset - 0.04
      self.adjustLaneOffset = self.params.get("LaneCurveBiasM")
      self.adjustCurveOffset = self.adjustLaneOffset #self.params.get("AdjustCurveOffset")
      self.lane_center_offset = self.params.get("LaneCenterOffset", return_default=True)

    self._refresh_edge_calibration(md)

    lane_lines = md.laneLines
    edges = md.roadEdges
    self.lane_position_geometry = None
    if (len(lane_lines) >= 4 and len(edges) >= 2 and len(md.laneLineProbs) >= 4 and
        len(md.roadEdgeStds) >= 2 and all(len(line.y) for line in (lane_lines[1], lane_lines[2], edges[0], edges[1]))):
      self.lane_position_geometry = (md.laneLineProbs[0], md.laneLineProbs[3],
                                     md.roadEdgeStds[0], md.roadEdgeStds[1],
                                     edges[0].y[0], edges[1].y[0], lane_lines[1].y[0], lane_lines[2].y[0])

    if len(lane_lines) >= 4 and len(lane_lines[0].t) == TRAJECTORY_SIZE:
      inner_left, inner_right = lane_lines[1], lane_lines[2]
      self.ll_t = (np.array(inner_left.t) + np.array(inner_right.t)) / 2
      self.ll_x = inner_left.x
      offset = self.total_camera_offset
      self.lll_y, self.rll_y = (np.array(line.y) + offset for line in (inner_left, inner_right))
      self.lll_prob, self.rll_prob = md.laneLineProbs[1], md.laneLineProbs[2]
      self.lll_std, self.rll_std = md.laneLineStds[1], md.laneLineStds[2]

    if len(edges[0].t) == TRAJECTORY_SIZE:
      self.le_y, self.re_y = (
        np.array(edge.y) + sign * md.roadEdgeStds[index] * 0.4
        for index, (edge, sign) in enumerate(((edges[0], 1), (edges[1], -1)))
      )
    else:
      self.le_y, self.re_y = self.lll_y, self.rll_y

    intent = md.meta.desireState
    if len(intent):
      self.l_lane_change_prob, self.r_lane_change_prob = (
        intent[log.Desire.laneChangeLeft], intent[log.Desire.laneChangeRight])

  def _refresh_edge_calibration(self, model):
    # KYD: retain the manual road-edge adjustment in model mode.
    if self.lanefull_mode or (self.left_edge_offset == 0.0 and self.right_edge_offset == 0.0):
      self.road_edge_offset = 0.0
    else:
      self._step_edge_offset(model)
    self.path_offset2 = self.road_edge_offset
    self.total_camera_offset = self.camera_offset + self.road_edge_offset

  def _step_edge_offset(self, model):
    p = model.laneLineProbs
    edge_quality = tuple(np.clip(1.0 - model.roadEdgeStds[index], 0.0, 1.0) for index in (0, 1))
    self.right_lane_to_right_edge_width = abs(self.rll_y[0] - model.roadEdges[1].y[0])
    self.left_lane_to_left_edge_width = abs(self.lll_y[0] - model.roadEdges[0].y[0])
    self.timer2 += DT_MDL
    if self.timer2 <= 1.0:
      return
    self.timer2 = 0.0
    remaining = self.road_edge_offset
    target = 0.0
    if not (p[0] < .2 and p[3] < .2):
      for quality, outer, inner, opposite, width, offset in (
        (edge_quality[1], p[3], p[2], p[0], self.right_lane_to_right_edge_width, self.right_edge_offset),
        (edge_quality[0], p[0], p[1], p[3], self.left_lane_to_left_edge_width, self.left_edge_offset),
      ):
        if quality > .3 and outer < .3 and inner > .4 and opposite >= outer and width < 2.6:
          if offset == 0.0:
            return
          target = offset
          break
    if remaining == target:
      return
    step_source = remaining if target == 0.0 else target
    step = max(.01, round(step_source / 5, 2))
    self.road_edge_offset = min(remaining + step, target) if remaining < target else max(remaining - step, target)

  def _get_lane_center_offset(self, CS, laneline_active):
    # Positive y is right. Keep this preference separate from camera calibration.
    value = self.lane_center_offset
    curvature = abs(self.lane_center_curvature)
    enabled = (laneline_active and not CS.leftBlinker and not CS.rightBlinker and
               not getattr(CS, 'steeringPressed', False) and
               value is not None and np.isfinite(value) and np.isfinite(curvature))
    target = 0.0
    if enabled:
      # Full preference on straight roads; fade out between radii 500m and 200m.
      curve_factor = np.interp(curvature, [0.002, 0.005], [1.0, 0.0])
      target = float(np.clip(value, -0.30, 0.30)) * curve_factor
    # Slew live changes in either direction before the normal confidence
    # and clearance checks. Driver overrides still release immediately.
    previous = self.lane_center_offset_filtered.x
    filtered = self.lane_center_offset_filtered.update(target)
    if enabled and curvature < .0015 and self.lane_position_class in ('left', 'left_open', 'middle'):
      step = .03*DT_MDL
      filtered = self.lane_center_offset_filtered.x = float(np.clip(filtered, previous-step, previous+step))
    if not enabled:
      return 0.0
    confidence = np.interp(self.d_prob, [0.3, 0.8], [0.0, 1.0])
    # Left preference is limited by measured clearance on the planned path.
    width_factor = np.interp(self.lane_width, [2.8, 3.0], [0.0, 1.0]) if filtered > 0. else 1.
    return float(filtered * confidence * width_factor)

  def _extended_preference(self, CS, path, requested):
    # The original 10 cm profile also serves curves and edge lanes. Apply
    # only the excess here, against the complete path and both current lines.
    if (not requested or not self.lane_position_ready or not self.narrow_right_ready or
        self.lane_position_class not in ('middle', 'left', 'left_open') or
        self.lane_position_candidate in ('right', 'single') or self.lane_path_weight < .9 or
        self.boundary_shift or self.narrow_right_shift or self.lane_change_multiplier <= .5 or
        not np.isfinite(CS.vEgo) or CS.vEgo <= 5. or not abs(self.lane_center_curvature) < .002 or
        getattr(CS, 'leftBlindspot' if requested < 0. else 'rightBlindspot', False)):
      return 0.
    model = self.narrow_road_model
    try:
      if (str(model.meta.desire) not in ('none', '0') or str(model.meta.laneChangeState) not in ('off', '0') or
          not all(.65 <= model.laneLineProbs[i] <= 1. and 0. <= model.laneLineStds[i] < .34 for i in (1, 2))):
        return 0.
      # A single variance spike may only wind down an existing shift.
      weak = max(model.laneLineStds[1], model.laneLineStds[2]) >= .25
      if weak and (min(model.laneLineProbs[1], model.laneLineProbs[2]) < .9 or
                   min(model.laneLineStds[1], model.laneLineStds[2]) >= .25):
        return 0.
      near = path[(path[:, 0] >= -.05) & (path[:, 0] <= min(15., CS.vEgo + 3.)), :2]
      if (len(near) < 3 or not np.all(np.isfinite(near)) or near[0, 0] > .5 or
          near[-1, 0] < 8. or not np.all(np.diff(near[:, 0]) > 0.)):
        return 0.
      stations = np.maximum(near[:, 0], 0.)
      left, right = (SingleLaneReference.samples(model.laneLines[i], stations) for i in (1, 2))
      width = right-left
      if not np.all((width > 2.65) & (width < 4.2)):
        return 0.
      side = -1 if requested < 0. else 1
      i = 0 if side < 0 else 1
      line = left if side < 0 else right
      room = side*(line-near[:, 1]) - 1.25 - .3*model.laneLineStds[i+1]
      edge_std = model.roadEdgeStds[i]
      if not np.isfinite(edge_std) or edge_std < 0.:
        return 0.
      if edge_std < .6:
        edge = SingleLaneReference.samples(model.roadEdges[i], stations)
        room = np.minimum(room, side*(edge-near[:, 1]) - 1.25 - .4*edge_std)
      # Start unwinding 5 cm before the hard clearance limit. A change in
      # confidence or width alone must not flip the shift on and off.
      clearance = float(np.min(room))
      limit = min(clearance, .30-side*(near[0, 1]-.5*(left[0]+right[0])))
      established = (not weak and self.lane_position_candidate == self.lane_position_class and
                     min(self.l_prob, self.r_prob) >= .85 and np.min(width) > 2.8)
      # Scale the extra 20 cm with the narrowest width in view. Avoid
      # building a large offset that a single uncertain line would cancel.
      width_factor = np.interp(np.min(width), [2.8, 3.5], [0., 1.])
      desired = abs(requested)*self.straight_manual_weight*width_factor if established else 0.
      target = min(desired, max(0., clearance-.05))
      previous = max(0., side*self.extended_lane_offset)
      step = (.10 if weak else .03)*DT_MDL
      return side*max(0., min(limit, abs(requested), float(np.clip(target, previous-step, previous+step))))
    except (AttributeError, IndexError, TypeError, ValueError):
      return 0.

  def _weak_right_paint_has_edge_support(self, left, right, edge, edge_std):
    if (self.lane_position_class != 'right' or self.lane_position_candidate != 'right' or
        self.l_prob < .8 or not .50 <= self.r_prob or not 0. <= edge_std < .5):
      return False
    width = right-left
    gap = edge-right
    return bool(np.all((2.6 < width) & (width < 4.2) & (-.1 <= gap) & (gap <= 1.4)))

  def _left_tracking_allowed(self, CS):
    return (self.narrow_right_ready and self.lane_change_multiplier > .5 and
            self.lane_position_class in ('left', 'left_open', 'middle') and
            not (CS.leftBlinker or CS.rightBlinker or CS.steeringPressed or getattr(CS, 'leftBlindspot', False)) and
            self.lane_center_offset is not None and self.lane_center_offset < 0. and
            abs(self.lane_center_curvature) < .002 and self.lane_path_weight >= .9 and
            str(self.narrow_road_model.meta.desire) in ('none', '0') and
            str(self.narrow_road_model.meta.laneChangeState) in ('off', '0'))

  def _straight_left_recovery(self, CS, path, corridor, center_shift):
    middle = self.lane_position_class == 'middle' and abs(self.lane_center_curvature) < .0015
    # The precision weight can briefly dip even with two continuous lines.
    # With current clearance and lane evidence, unwind rather than drop.
    fading = (middle and self.straight_left_shift > 0. and
              min(self.l_prob, self.r_prob) < .8 and min(self.lll_prob, self.rll_prob) >= .9 and
              max(self.lll_std, self.rll_std) < .25)
    if (corridor is None or self.lane_position_geometry is None or not self._left_tracking_allowed(CS) or
        self.lane_position_candidate in ('single', 'right') or
        self.applied_lane_center_offset >= -.005 or self.boundary_shift or self.narrow_right_shift or
        center_shift > 0. or (min(self.l_prob, self.r_prob) < .8 and not fading) or
        not 5. < CS.vEgo < 80./3.6 or not np.all(np.isfinite(path[:, :2]))):
      self.straight_left_time = self.straight_left_shift = 0.
      return 0.
    stations, clearance = corridor
    left, right = self.lane_position_geometry[-2:]
    error = -.5*(left+right)
    if (not 2.8 < right-left < 3.8 or stations[-1] < 8. or
        not np.all(np.isfinite(clearance)) or not np.all(np.diff(path[:, 0]) > 0.)):
      self.straight_left_time = self.straight_left_shift = 0.
      return 0.
    # A transient change of lane class can only unwind an existing shift.
    confirmed = self.lane_position_candidate == self.lane_position_class and min(self.l_prob, self.r_prob) >= .85
    # Require sustained right drift to start. Once correcting, measure
    # convergence against the requested position even at lane centre.
    tracking_error = error
    if middle and self.straight_left_shift > 0.:
      tracking_error -= self.applied_lane_center_offset
    if confirmed and tracking_error > .025:
      self.straight_left_time = min(1., self.straight_left_time+DT_MDL)
    elif middle and tracking_error > .015:
      self.straight_left_time = max(0., self.straight_left_time-DT_MDL)
    else:
      self.straight_left_time = 0.
    target = 0.
    if confirmed and self.straight_left_time >= .5 and np.interp(8., path[:, 0], path[:, 1]) < 0.:
      target = .04 * (1.-self.straight_manual_weight) * np.interp(error, [.02, .06], [0., 1.])
      target *= np.interp(abs(self.lane_center_curvature), [.001, .002], [1., 0.])
      target *= np.interp(CS.vEgo*3.6, [70., 80.], [1., 0.])
    # The existing centre recovery counts toward the same shift.
    room = np.min(clearance) - self.applied_near_left_offset - .03
    unused = path[0, 1] + error - max(-.1, self.applied_lane_center_offset)
    step = .03*DT_MDL
    # In an established middle lane the straight profile already uses
    # the manual preference. Correct a persistent residual only while the
    # car is still right of its target and the near and preview paths agree.
    if middle and self.applied_lane_center_offset <= -.02:
      # Limit total bias to 10 cm, with at most 3 cm beyond the manual setting.
      unused = path[0, 1] + error + min(.1, .03-self.applied_lane_center_offset)
      if (confirmed and self.straight_left_time >= .5 and
          min(-path[0, 1], -np.interp(8., path[:, 0], path[:, 1])) > .035):
        residual = min(.03, -.5*self.applied_lane_center_offset) * np.interp(tracking_error, [.025, .09], [0., 1.])
        target = max(target, residual*self.straight_manual_weight*np.interp(CS.vEgo*3.6, [65., 80.], [1., 0.]))
      step = (.015 if target > self.straight_left_shift else .01)*DT_MDL
    if unused < 1e-6:
      unused = 0.
    self.straight_left_shift += float(np.clip(target-self.straight_left_shift, -step, step))
    self.straight_left_shift = max(0., min(self.straight_left_shift, room, unused))
    return min(0., -self.straight_left_shift-center_shift)

  def _update_left_tracking(self, CS, path, corridor, center_shift):
    # KYD: Increase path tracking only while the car is right of a verified straight target.
    # The reference, steering limits and the user's stored MPC weights stay unchanged.
    if (corridor is None or not self._left_tracking_allowed(CS) or self.applied_lane_center_offset >= -.005 or
        self.lane_position_candidate in ('single', 'right') or self.boundary_shift or self.narrow_right_shift or
        min(self.l_prob, self.r_prob) < .8 or not 5. < CS.vEgo < 80./3.6):
      self.left_tracking_gain = 0.
      return
    stations, clearance = corridor
    final_room = clearance + self.applied_lane_center_offset + center_shift
    if (stations[-1] < 8. or not np.all(final_room >= .03) or not np.all(np.isfinite(path[:, :2])) or
        not np.all(np.diff(path[:, 0]) > 0.)):
      self.left_tracking_gain = 0.
      return
    error = min(-path[0, 1], -np.interp(8., path[:, 0], path[:, 1]))
    if error <= 0.:
      self.left_tracking_gain = 0.
      return
    # Only build extra tracking after confirmed right drift. Use the
    # smaller near/preview error so the boost fades as the car converges.
    confirmed = self.lane_position_candidate == self.lane_position_class
    target = .4 * np.interp(error, [.04, .16], [0., 1.])
    if confirmed and self.straight_left_time >= .5:
      target += .3 * np.interp(error, [.06, .15], [0., 1.])
    elif not confirmed:
      target = 0.
    target *= np.interp(abs(self.lane_center_curvature), [.001, .002], [1., 0.])
    target *= np.interp(CS.vEgo * 3.6, [65., 80.], [1., 0.])
    # Smooth small fluctuations and bound the change in either direction.
    delta = (target-self.left_tracking_gain) * DT_MDL / (.35+DT_MDL)
    self.left_tracking_gain += float(np.clip(delta, -.6*DT_MDL, .4*DT_MDL))

  def _lane_preference_limits(self, CS, path_xyz, offset, *, rightmost=False, profile_left=0.):
    model = self.narrow_road_model
    if not (self.lane_position_ready and model is not None and
            np.isfinite(CS.vEgo) and CS.vEgo > 0.):
      return 0., None, None
    near = path_xyz[(path_xyz[:,0] >= -.05) & (path_xyz[:,0] <= min(15., CS.vEgo+3.)), :2]
    if len(near) < 3 or not np.all(np.isfinite(near)) or not np.all(np.diff(near[:,0]) > 0.) or near[0,0] > .5:
      return 0., None, None
    try:
      probs, stds = model.laneLineProbs, model.laneLineStds
      left_valid = .65 <= probs[1] <= 1. and 0. <= stds[1] < .25
      right_valid = .65 <= probs[2] <= 1. and 0. <= stds[2] < .25
      can_use_weak_right = rightmost and .50 <= probs[2] <= 1. and 0. <= stds[2] < .30
      # KYD: Bridge one flickering line using current geometry only. A weak frame
      # cannot start, strengthen or renew a left preference.
      weak = not left_valid or not (right_valid or can_use_weak_right)
      if weak:
        if rightmost or self.confirmed_left_preference is None or not self._left_tracking_allowed(CS):
          return 0., None, None
        stamp, confirmed, last_seen = self.confirmed_left_preference
        elapsed = (getattr(model, 'timestampEof', 0)-stamp)*1e-9
        age = max(elapsed, time.monotonic()-last_seen)
        if (elapsed <= 0. or age >= .60 or
            not ((left_valid and probs[1] >= .8) or (right_valid and probs[2] >= .8)) or
            not all(.45 <= probs[i] <= 1. and 0. <= stds[i] < .4 for i in (1, 2))):
          return 0., None, None
      stations = np.maximum(near[:,0], 0.)
      left = SingleLaneReference.samples(model.laneLines[1], stations)
      right = SingleLaneReference.samples(model.laneLines[2], stations)
      if np.any(left >= right):
        return 0., None, None
      path_y = near[:,1]+offset
      left_bound = left+1.25+.3*stds[1]
      if len(model.roadEdgeStds) and 0. <= model.roadEdgeStds[0] < .6:
        edge = SingleLaneReference.samples(model.roadEdges[0], stations)
        left_bound = np.maximum(left_bound, edge+1.25+.4*model.roadEdgeStds[0])
      clearance = path_y-left_bound
      low = min(0., float(-np.min(clearance)))
      if weak:
        width = right-left
        if not np.all((width > 2.65) & (width < 4.2)) or np.ptp(width) > .35:
          return 0., None, None
        keep = min(np.interp(age, [.25, .60], [1., 0.]),
                   np.interp(max(stds[1], stds[2]), [.25, .40], [1., 0.]))
        # Hold a verified middle-lane preference across a very short
        # variance spike only when both lines still agree on a clear corridor.
        stable = (self.lane_position_class == 'middle' and self.lane_position_candidate in ('middle', 'unknown') and
                  age <= .15 and min(probs[1], probs[2]) >= .9 and max(stds[1], stds[2]) < .34 and
                  2.9 < np.min(width) and np.max(width) < 3.7 and np.ptp(width) < .10 and
                  abs(self.lane_center_curvature) < .0015 and
                  np.min(clearance)+profile_left+confirmed >= .06)
        if stable:
          keep = 1.
        limit = max(self.applied_lane_center_offset, confirmed*keep, self.lane_center_offset)
        # The stored limit is manual only. Include the profile once when
        # comparing it with the combined geometric bound.
        return min(0., max(low, limit+profile_left)), None, None
      if not rightmost or len(model.roadEdgeStds)<2 or not 0. <= model.roadEdgeStds[1] < .6:
        return low, None, (stations, clearance)
      edge = SingleLaneReference.samples(model.roadEdges[1], stations)
      if not right_valid and not self._weak_right_paint_has_edge_support(left, right, edge, model.roadEdgeStds[1]):
        return low, None, (stations, clearance)
      right_bound = np.minimum(right-1.25-.3*stds[2], edge-1.25-.4*model.roadEdgeStds[1])
      target = (left+right)*.5+RIGHT_EDGE_PREFERENCE
      return low, float(np.min(np.minimum(target, right_bound)-path_y)), (stations, clearance)
    except (AttributeError, IndexError, TypeError, ValueError):
      return 0., None, None

  def _apply_lane_preference(self, CS, preference, rightmost, position_delta, low, high):
    previous = self.applied_lane_center_offset
    step = .03*DT_MDL
    if not rightmost:
      if preference >= 0.:
        return preference
      return max(preference, low, min(0.,previous)-step)

    if (CS.leftBlinker or CS.rightBlinker or getattr(CS, 'steeringPressed', False) or
        self.lane_change_multiplier <= .5 or not np.isfinite(self.lane_center_curvature)):
      return 0.
    if self.lane_position_candidate != 'right' or getattr(CS, 'rightBlindspot', False):
      return min(0.,previous+step)
    if high is None:
      return min(0.,previous+step)
    # Blend out the straight preference as the existing curve profile takes over.
    straight_weight = float(np.interp(abs(self.lane_center_curvature), [.0015, .0035], [1., 0.]))
    target = np.clip(high, -.1, RIGHT_EDGE_PREFERENCE)*straight_weight
    # Rate-limit the combined profile and preference, including on lane acquisition.
    previous -= position_delta
    blended = float(np.clip(target, previous-step, previous+step))
    limit = max(-.1,high) if straight_weight > 0. else max(0.,high)
    return max(low, min(blended, limit))

  def _yellow_neighbor_visible(self, CS, active):
    # Keep only short-lived evidence of an adjacent lane. Weak paint can
    # spend accumulated time, but cannot establish or renew it.
    geometry = self.lane_position_geometry
    if not (active and self.lane_position_ready and self.narrow_right_ready and
            self.lane_position_class == 'unknown' and self.lane_change_multiplier > .5 and
            self.lane_width_right >= 2.5 and geometry is not None and np.all(np.isfinite(geometry)) and
            20 <= getattr(CS, 'leftLaneLine', 0) < 30 and
            not (CS.leftBlinker or CS.rightBlinker or CS.steeringPressed or getattr(CS, 'leftBlindspot', False))):
      self.yellow_neighbor_time = 0.
      return False
    _, outer, _, std, _, edge, _, right = geometry
    if outer < .1 or (0. <= std < .6 and -.1 <= edge-right <= 1.8):
      self.yellow_neighbor_time = 0.
    elif outer >= .3:
      self.yellow_neighbor_time = min(.6, self.yellow_neighbor_time+2.*DT_MDL)
    else:
      self.yellow_neighbor_time = max(0., self.yellow_neighbor_time-DT_MDL)
    return self.yellow_neighbor_time >= .15

  def _near_left_preference(self, path_x, requested, applied, corridor, *, eligible, retain=False):
    # A distant pinch point can block a uniform offset while the near path
    # still has clearance. Let at most 2 cm fade out before the pinch point.
    previous = self.applied_near_left_offset
    self.applied_near_left_offset = -min(0., applied)
    remaining = applied-requested
    if not eligible or corridor is None or remaining <= 0. or abs(self.lane_center_curvature) > .002:
      return 0.
    stations, clearance = corridor
    available = clearance+applied
    tight = np.flatnonzero(available <= 1e-6)
    # While the uniform offset ramps back in, taper the remaining local
    # correction to zero at the last checked station if the pinch has gone.
    stop = tight[0] if len(tight) else len(stations)-1
    if stations[stop] < 6. or (not len(tight) and (not retain or previous <= -applied)):
      return 0.
    end = stations[stop]

    def weight(x):
      t = np.clip((x-2.)/(end-2.), 0., 1.)
      return (1.-t)**3*(1.+3.*t+6.*t**2)

    near_weights = weight(stations[:stop])
    room = float(np.min(available[:stop]/near_weights))
    step = .03*DT_MDL if len(tight) else 0.
    shift = min(.02, remaining, room, max(0., previous+applied+step))
    self.applied_near_left_offset += shift
    return -shift*weight(path_x)

  def _edge_curve_preference(self, CS, path_xyz, side, *, reference_offset=0.):
    toward_edge = side*self.curvature > 0.
    preference = LEFT_EDGE_CURVE_PREFERENCE if side < 0 else RIGHT_EDGE_PREFERENCE
    if (side < 0 and toward_edge and 20 <= getattr(CS, 'leftLaneLine', 0) < 30 and
        self.lane_center_offset is not None and self.lane_center_offset < 0. and reference_offset == 0.):
      # Retain up to the normal leftmost straight preference in the bend.
      preference = max(preference, min(-self.lane_center_offset*LEFT_STRAIGHT_PREFERENCE_SCALE,
                                       LEFT_STRAIGHT_PREFERENCE_LIMIT)+LEFT_STRAIGHT_EDGE_EXTRA)
    if not toward_edge:
      preference -= OPPOSITE_EDGE_CURVE_REDUCTION
    model = self.narrow_road_model
    blindspot = getattr(CS, 'leftBlindspot' if side < 0 else 'rightBlindspot', False)
    if model is None or path_xyz is None or blindspot or not np.isfinite(CS.vEgo) or CS.vEgo <= 0.:
      return 0.
    x = path_xyz[:,0]
    near = path_xyz[(x >= -.05) & (x <= min(15., CS.vEgo+3.)), :2]
    if len(near) < 3 or not np.all(np.isfinite(near)) or not np.all(np.diff(near[:,0]) > 0.) or near[0,0] > .5:
      return 0.
    line_idx, edge_idx = (1, 0) if side < 0 else (2, 1)
    try:
      line_std = model.laneLineStds[line_idx]
      edge_std = model.roadEdgeStds[edge_idx]
      weak_right = side > 0 and self.r_prob < .8
      if not (0. <= line_std < (.30 if weak_right else .25) and 0. <= edge_std < .6):
        return 0.
      stations = np.maximum(near[:,0], 0.)
      line = SingleLaneReference.samples(model.laneLines[line_idx], stations)
      edge = SingleLaneReference.samples(model.roadEdges[edge_idx], stations)
      if weak_right:
        left = SingleLaneReference.samples(model.laneLines[1], stations)
        if not (.50 <= model.laneLineProbs[2] <= 1. and self._weak_right_paint_has_edge_support(left, line, edge, edge_std)):
          return 0.
      # The centered path already subtracts the camera contribution below.
      centered_y = near[:,1]-self.total_camera_offset+reference_offset
      room = np.minimum(side*(line-centered_y)-1.25-.3*line_std,
                        side*(edge-centered_y)-1.25-.4*edge_std)
      return side*float(np.clip(np.min(room), 0., preference))
    except (AttributeError, IndexError, TypeError, ValueError):
      return 0.

  def _get_lane_position_offset(self, CS, laneline_active, *, lane_center_offset=0., path_xyz=None):
    # Reproduce manual CameraLateralOffsetM choices without writing global Params.
    self.straight_manual_weight = 0.
    geometry = self.lane_position_geometry
    values = (self.lane_width_left, self.lane_width_right, self.l_prob, self.r_prob,
              self.total_camera_offset, self.d_prob)
    geometry_valid = geometry is not None and np.all(np.isfinite((*geometry, *values)))
    observing = (self.lane_position_ready and self.lane_change_multiplier > .5 and
               not CS.leftBlinker and not CS.rightBlinker)
    # Observe while the driver steers; application still yields to the driver.
    enabled = observing and laneline_active and not getattr(CS, 'steeringPressed', False)
    candidate = 'unknown'
    right_with_weak_paint = False
    valid = False
    if geometry_valid:
      outer_left, outer_right, std_left, std_right, edge_left, edge_right, lane_left, lane_right = geometry
      width = lane_right-lane_left
      single_reference = self.single_lane_reference.supported
      normal_width = 2.6 < width < 4.2
      valid = (normal_width and min(self.l_prob, self.r_prob) >= .75) or single_reference
    if observing and geometry_valid:
      left_close = 0. <= std_left < .6 and -.1 <= lane_left-edge_left <= 1.8
      right_close = 0. <= std_right < .6 and -.1 <= edge_right-lane_right <= 1.8
      left_neighbor = self.lane_width_left > 2.2 and outer_left > .3 and not left_close
      right_neighbor = self.lane_width_right > 2.2 and outer_right > .3 and not right_close
      # Hyundai's packed field: colour*10 + type. Zero/unknown is not white.
      left_code = getattr(CS, 'leftLaneLine', 0)
      left_yellow = np.isfinite(left_code) and 20 <= left_code < 30
      left_white = np.isfinite(left_code) and 10 <= left_code < 20
      # KYD: A clear curb/shoulder and a confirmed left neighbor can bridge weak right paint.
      right_with_weak_paint = (normal_width and self.l_prob >= .75 and self.r_prob >= .50 and
                               right_close and std_right < .50 and self.lane_width_right < 1.8 and
                               left_neighbor and left_white and outer_right < .2)
      if not valid:
        if right_with_weak_paint:
          candidate = 'right'
      elif single_reference:
        candidate = 'single'
      elif (right_close and not right_neighbor and self.lane_width_right < 1.8 and
          ((left_yellow and outer_right < .2) or
           (left_close and self.lane_width_left < 1.8 and max(outer_left, outer_right) < .2))):
        candidate = 'single'
      # While rounding a divider the far right paint can disappear. Only
      # bridge a recently confirmed left lane with current edge evidence.
      elif (left_close and left_yellow and self.lane_position_class == 'left' and
            self.right_neighbor_age <= 2.5 and self.curvature < -.0015 and
            min(self.l_prob, self.r_prob) >= .8 and 0. < self.lane_width_left < 1.8 and
            self.lane_width_right >= 2.8 and outer_left < .3 and .1 <= outer_right <= .3 and
            edge_right-lane_right >= 2.8 and not right_close):
        candidate = 'left'
      elif left_close and right_neighbor:
        # A reliable nearby road edge supports the bounded leftmost profile.
        # Road edges are a proxy for a physical boundary, not a barrier detector.
        candidate = 'left'
      elif left_yellow and right_neighbor:
        # A yellow centre line alone does not establish a physical divider.
        # Keep slightly farther from the opposing side until an edge is reliable.
        candidate = 'left_open'
      elif right_close and left_neighbor and left_white and outer_right < .2:
        candidate = 'right'
      elif left_neighbor and right_neighbor and left_white:
        candidate = 'middle'

    if not observing or not geometry_valid or candidate not in ('left', 'unknown'):
      self.right_neighbor_age = float('inf')
    elif candidate == 'left' and right_neighbor:
      self.right_neighbor_age = 0.
    else:
      self.right_neighbor_age += DT_MDL

    if candidate != self.lane_position_candidate:
      self.lane_position_candidate = candidate
      self.lane_position_confirm = 0.
    self.lane_position_confirm = min(2., self.lane_position_confirm+DT_MDL)
    if candidate != 'unknown':
      self.lane_position_missing = 0.
      if self.lane_position_confirm >= 1.5:
        self.lane_position_class = candidate
    else:
      self.lane_position_missing += DT_MDL
      if self.lane_position_missing > 1.5:
        self.lane_position_class = 'unknown'

    target = self.lane_position_offset if enabled and self.lane_position_class != 'unknown' and self.lane_position_missing <= 1.5 else 0.
    valid = valid or (right_with_weak_paint and self.lane_position_class == 'right')
    if enabled and valid:
      self.lane_position_camera_target = LANE_CAMERA_PROFILES[self.lane_position_class]
      # CameraLateralOffsetM currently contributes once to lane geometry (weighted
      # by d_prob), and twice through legacy calibration. Compensate exactly
      # once, including the old edge offset, rather than stacking preferences.
      target = (self.lane_position_camera_target-self.total_camera_offset)*(2.+self.d_prob)
      aligned_offset = (self.total_camera_offset + self._road_bias_filter.x +
                        2.*(self.path_offset+self.path_offset2) + lane_center_offset)
      if path_xyz is not None and self.lane_position_class in ('left', 'left_open', 'middle'):
        # Apply metres one-for-one on straights. Keep the old profile at
        # bend entry and let the existing curve blend take over from there.
        curvature = max(abs(self.curvature), abs(self.lane_center_curvature))
        if np.isfinite(curvature):
          self.straight_manual_weight = float(np.interp(curvature, [.001, .0015], [1., 0.]))
        bend_preference = max(LEFT_STRAIGHT_PREFERENCE_SCALE*lane_center_offset, -LEFT_STRAIGHT_PREFERENCE_LIMIT)
        straight_preference = bend_preference + self.straight_manual_weight*(lane_center_offset-bend_preference)
        if candidate == 'left' and self.lane_position_class == 'left' and not getattr(CS, 'leftBlindspot', False):
          straight_preference -= LEFT_STRAIGHT_EDGE_EXTRA
          if std_left < .45 and (lane_center_offset <= 0. or self.straight_manual_weight > 0.):
            # KYD: use the same forward clearance checks with the existing left offset included.
            extra = -self._edge_curve_preference(CS, path_xyz, -1, reference_offset=straight_preference)
            straight_weight = float(np.interp(abs(self.lane_center_curvature), [.0015, .0025], [1., 0.]))
            # Keep the edge bonus continuous through zero on a straight.
            if lane_center_offset > 0.:
              straight_weight *= self.straight_manual_weight
            straight_preference -= min(.02, extra)*straight_weight
        target = straight_preference-aligned_offset

      curve_lines = min(self.l_prob, self.r_prob) >= .8 or (candidate == 'right' and right_with_weak_paint and self.l_prob >= .8)
      if (candidate == self.lane_position_class and candidate in ('left', 'left_open', 'middle', 'right') and
          curve_lines and np.isfinite(self.curvature)):
        curve_weight = float(np.interp(abs(self.curvature), [.0015, .0035], [0., 1.]))
        curve_preference = 0.
        if curve_weight > 0. and candidate in ('left', 'right'):
          curve_preference = self._edge_curve_preference(CS, path_xyz, -1 if candidate == 'left' else 1)
        target = (1.-curve_weight)*target + curve_weight*(curve_preference-aligned_offset)
    # Observe through model mode; apply only in lane mode, with a bounded
    # 3 cm/s profile shift (old-profile fade-out remains 1.5 cm/s).
    # The previous offset also fades out through lane/model/manual transitions.
    rate = .03 if enabled and valid and self.lane_position_class != 'unknown' else .015
    self.lane_position_offset += float(np.clip(target-self.lane_position_offset, -rate*DT_MDL, rate*DT_MDL))
    self.effective_camera_offset = self.total_camera_offset+self.lane_position_offset/(2.+max(0., self.d_prob))
    return self.lane_position_offset

  def _lane_centerline(self, speed):
    # KYD: keep the cached width unless both inner lines have enough confidence.
    separation = self.rll_y - self.lll_y
    lookahead = np.array((0.0, 1.5, 3.0)) * (speed + 7)
    forecast_width = np.interp(lookahead, self.ll_x, separation)
    width_quality = min(np.interp(forecast_width, (4.5, 6.0), (1.0, 0.0)))
    precision = np.interp((self.lll_std, self.rll_std), (.15, .3), (1.0, 0.0))
    self.l_prob, self.r_prob = (
      (raw * width_quality) * quality
      for raw, quality in zip((self.lll_prob, self.rll_prob), precision, strict=True)
    )
    update_width = self.l_prob > .5 and self.r_prob > .5 and self.lane_change_multiplier > .5
    sample = abs(separation[0]) if update_width else self.lane_width_last
    self.lane_width_estimate.update(sample)
    self.lane_width = self.lane_width_estimate.x
    if update_width:
      self.lane_width_last = self.lane_width
    self.d_prob = 1.0 if update_width else max(self.l_prob, self.r_prob)

    # Keep the separate inward projections to preserve numerical rounding.
    half_width = min(4.0, self.lane_width) / 2.0
    return ((self.lll_y + half_width) + (self.rll_y - half_width)) / 2.0

  def _update_road_bias(self, speed, curve_speed):
    # KYD: filter the signed curve and neighbor-lane adjustments before path blending.
    widths = (self.lane_width_left, self.lane_width_right)
    for smoother, width in zip(self._neighbor_width_filters, widths, strict=True):
      if width > 0:
        smoother.update(width)
    left, right = (smoother.x for smoother in self._neighbor_width_filters)
    neighbors_symmetric = (left > 2.2 and right > 2.2) or (left < 2.0 and right < 2.0)
    neighbor_shift = 0.0
    if not self.lanefull_mode and not neighbors_symmetric:
      preference = self.adjustLaneOffset if left > right else -self.adjustLaneOffset
      neighbor_shift = np.interp(self.lane_width, (2.5, 2.9), (0.0, preference))
    bend_shift = np.interp(abs(curve_speed), (50, 200), (self.adjustCurveOffset, 0.0)) * np.sign(curve_speed)
    combined = bend_shift + neighbor_shift if bend_shift * neighbor_shift < 0 else max(bend_shift, neighbor_shift, key=abs)
    shift = np.clip(combined + 0.0, -.4, .4)
    self.d_prob *= self.lane_change_multiplier
    if not self.lane_change_multiplier < .5:
      self._road_bias_filter.update(np.interp(self.d_prob, (0, .3), (0, shift)))
    self.d_prob *= np.interp(speed * 3.6, (5., 10.), (0.0, 1.0))

  def _manual_right_change(self, cs):
    # A brief stalk tap may end while BSD still blocks the request. Yield
    # some lane centering only to a driver already steering, never to a lamp.
    if not (self.lane_position_ready and self.narrow_right_ready and self.lanefull_mode and
            self.lane_change_multiplier > .5 and getattr(cs, 'blinkerStalkSupported', False) and
            cs.blinkerStalkValid and cs.canValid and not (cs.leftBlinker or cs.leftBlinkerStalk) and
            cs.vEgo >= 30./3.6 and (cs.rightBlinker or cs.rightBlinkerStalk)):
      self.right_tap_remaining = self.right_clear_time = 0.
      return False
    if cs.rightBlinkerStalk and cs.rightBlindspot:
      self.right_tap_remaining = 2.
    else:
      self.right_tap_remaining = max(0., self.right_tap_remaining-DT_MDL)
    self.right_clear_time = 0. if cs.rightBlindspot else min(1., self.right_clear_time+DT_MDL)
    if cs.steeringPressed and cs.steeringTorque > 0.:
      self.right_tap_remaining = 0.
    return (self.right_tap_remaining > 0. and self.right_clear_time >= .5 and
            not cs.rightBlinkerStalk and cs.rightBlinker and cs.steeringPressed and cs.steeringTorque < 0. and
            10 <= cs.rightLaneLine < 20 and self.lane_width_right > 2.5 and self.r_prob >= .75)

  def _blend_lane_reference(self, CS, path_t, path_x, lateral, centerline):
    manual_right = self._manual_right_change(CS)
    # KYD: blend the lane path only after confirmation and retain a bounded release from it.
    original_model_y = lateral.copy()
    laneline_active = False
    next_lane_weight = 0.0
    # Preserve an established lane path through only a brief, mild confidence
    # dip. Explicit mode/maneuver releases and major confidence loss are immediate.
    mild_dip = (self.lanefull_mode and self.lane_change_multiplier > .5 and
                not CS.leftBlinker and not CS.rightBlinker and
                self.lane_path_weight > 0. and .2 < self.d_prob <= .3)
    self.lane_confidence_misses = self.lane_confidence_misses + 1 if mild_dip else 0
    if self.d_prob > .3:
      self.d_prob_count += 1
    elif not mild_dip or self.lane_confidence_misses * DT_MDL > .15 + 1e-9:
      self.d_prob_count = 0
    if self.lanefull_mode and self.d_prob_count > int(1 / DT_MDL):
      laneline_active = True
      safe_idxs = np.isfinite(self.ll_t)
      if safe_idxs[0]:
        aligned_center = align_lane_center(path_t, path_x, self.ll_t[safe_idxs],
                                           np.asarray(self.ll_x)[safe_idxs], centerline[safe_idxs])
        # After the existing confirmation, acquire the lane path over 0.5 s.
        # Loss of confidence or leaving lane mode still releases it immediately.
        next_lane_weight = min(self.d_prob, self.lane_path_weight + DT_MDL / 0.5)
        if manual_right:
          # Only reduce an opposing correction. Keep the normal acquisition
          # ramp for recovery and the existing boundary guards downstream.
          delta = np.interp(10., path_x, lateral-aligned_center)
          if 0. < delta < .6:
            limit = max(.5, 1. - .15/delta)
            next_lane_weight = min(next_lane_weight, max(limit, self.lane_path_weight-.1))
        lateral[:] = next_lane_weight * aligned_center + (1.0 - next_lane_weight) * lateral
    release_allowed = (self.lane_position_ready and self.narrow_right_ready and
                       self.lane_change_multiplier>.5 and not CS.leftBlinker and
                       not CS.rightBlinker and not getattr(CS,'steeringPressed',False))
    if laneline_active:
      self.lane_release_delta = lateral - original_model_y
      self.lane_release_remaining = .35
    elif release_allowed and self.lane_release_remaining>0.:
      self.lane_release_remaining = max(0.,self.lane_release_remaining-DT_MDL)
      lateral[:] += np.clip(self.lane_release_delta, -.15, .15) * (self.lane_release_remaining / .35)
    else:
      self.lane_release_remaining = 0.
    self.lane_path_weight = next_lane_weight
    return laneline_active

  def get_d_path(self, CS, v_ego, path_t, path_xyz, curve_speed):
    centerline = self._lane_centerline(v_ego)
    self._update_road_bias(v_ego, curve_speed)
    laneline_active = self._blend_lane_reference(CS, path_t, path_xyz[:, 0], path_xyz[:, 1], centerline)
    self._apply_path_offsets(CS, path_xyz, laneline_active)
    return path_xyz, laneline_active

  def _apply_path_offsets(self, CS, path_xyz, laneline_active):
    # KYD: apply calibration and road-boundary guards after lane/model blending.
    reference_model = self.narrow_road_model
    reference_stamp = getattr(reference_model, 'timestampEof', 0)*1e-9
    self.single_lane_reference.update(
      reference_model, CS, self.lane_center_curvature, reference_stamp, time.monotonic(),
      enabled=(self.narrow_right_ready and not self.single_lane_highway))
    previous_position_offset = self.lane_position_offset + self.narrow_right_shift
    manual = self._get_lane_center_offset(CS, laneline_active)
    # Split the filtered preference before scaling for lane confidence
    # and width so the extended range cannot bypass the original fade.
    lane_center_offset = manual * (.10 / max(.10, abs(self.lane_center_offset_filtered.x)))
    excess = manual - lane_center_offset
    position_offset = self._get_lane_position_offset(
      CS, laneline_active, lane_center_offset=0. if self.lane_position_class == 'right' else lane_center_offset,
      path_xyz=path_xyz)
    rightmost = laneline_active and self.lane_position_class == 'right'
    calibration_offset = 2.0 * (self.path_offset + self.path_offset2)
    base_offset = self._road_bias_filter.x + calibration_offset
    geometry = self.lane_position_geometry
    if geometry is not None and np.all(np.isfinite(geometry)) and laneline_active:
      _, _, std_left, std_right, edge_left, edge_right, lane_left, lane_right = geometry
      # Bound the complete desired first path point, not each offset separately.
      low = lane_left+1.25
      high = lane_right-1.25
      if 0. <= std_left < .6:
        low = max(low, edge_left+1.25)
      if 0. <= std_right < .6:
        high = min(high, edge_right-1.25)
      if low <= high:
        base_point = path_xyz[0,1]+base_offset+(0. if rightmost else max(0.,lane_center_offset))
        # A new profile must not worsen a margin already used by the base path.
        position_offset = float(np.clip(position_offset, min(0., low-base_point), max(0., high-base_point)))
        self.lane_position_offset = position_offset
        self.effective_camera_offset = self.total_camera_offset+position_offset/(2.+max(0., self.d_prob))
    # Charge leftward profile compensation against the same forward
    # clearance as the manual offset, including on briefly weak paint.
    profile_left = min(position_offset, 0.) if self.straight_manual_weight > 0. and lane_center_offset < 0. else 0.
    low, high, corridor = 0., None, None
    if rightmost or lane_center_offset < 0.:
      low, high, corridor = self._lane_preference_limits(
        CS, path_xyz, base_offset+position_offset-profile_left, rightmost=rightmost, profile_left=profile_left)
    if profile_left < 0.:
      position_offset = max(profile_left, low)
      self.lane_position_offset = position_offset
      self.effective_camera_offset = self.total_camera_offset+position_offset/(2.+max(0., self.d_prob))
      low -= position_offset
      if corridor is not None:
        corridor = (corridor[0], corridor[1]+position_offset)
    requested_offset = lane_center_offset
    lane_center_offset = self._apply_lane_preference(
      CS, requested_offset, rightmost, position_offset-previous_position_offset, low, high)
    self.applied_lane_center_offset = lane_center_offset
    if rightmost or lane_center_offset >= 0. or not self._left_tracking_allowed(CS):
      self.confirmed_left_preference = None
    elif corridor is not None:
      stamp = getattr(reference_model, 'timestampEof', 0)
      self.confirmed_left_preference = (stamp, lane_center_offset, time.monotonic()) if stamp > 0 else None
    middle_geometry = (self.lane_position_class == 'unknown' and self.lane_width_left>2.2 and
                       self.lane_width_right>2.2 and geometry is not None and geometry[0]>.3 and geometry[1]>.3)
    yellow_neighbor = self._yellow_neighbor_visible(CS, laneline_active)
    near_offset = self._near_left_preference(
      path_xyz[:,0], requested_offset, lane_center_offset, corridor,
      retain=yellow_neighbor, eligible=middle_geometry or yellow_neighbor or self.lane_position_class in ('left','left_open','middle'))
    base_path = path_xyz.copy()
    base_path[:,1] += base_offset + position_offset + lane_center_offset + near_offset
    # Only narrow rightmost corridors get this preference, in either path mode.
    requested_shift = ((.04-self.effective_camera_offset)*(2.+self.lane_path_weight)
                       - min(0.,lane_center_offset))
    self.narrow_right_shift = self.narrow_road_bias.update(
      self.narrow_road_model, CS, base_path, self.narrow_road_curvature, requested_shift,
      enabled=self.narrow_right_ready and self.lane_position_ready and self.lane_change_multiplier>.5)
    if laneline_active and self.single_lane_reference.supported:
      # Re-evaluate against the final calibrated lane path, not the raw model path.
      # The shared reference shift is an alternative, never an additive second bias.
      self.narrow_right_shift = max(self.narrow_right_shift, self.single_lane_reference.for_path(base_path))
    if rightmost:
      # The rightmost lane profile already manages the lateral preference.
      self.narrow_right_shift = 0.
    path_xyz[:, 1] = base_path[:,1] + self.narrow_right_shift
    self.boundary_shift = self.boundary_guard.update(
      self.narrow_road_model, CS, path_xyz,
      enabled=self.narrow_right_ready and self.lane_position_ready and self.lane_change_multiplier>.5)
    path_xyz[:,1] += self.boundary_shift
    middle_lane = self.lane_position_candidate == 'middle' and self.lane_center_curvature >= .0007
    yellow_context = (laneline_active and self.lane_position_ready and self.narrow_right_ready and
                      self.lane_change_multiplier > .5 and self.lane_position_class in ('left_open', 'unknown') and
                      self.lane_width_right > 2.2 and geometry is not None and
                      20 <= getattr(CS, 'leftLaneLine', 0) < 30 and
                      not (CS.leftBlinker or CS.rightBlinker or CS.steeringPressed or getattr(CS, 'leftBlindspot', False)))
    if not yellow_context:
      self.right_neighbor_hold = 0.
    elif geometry[1] >= .30:
      self.right_neighbor_hold = .25
    else:
      self.right_neighbor_hold = max(0., self.right_neighbor_hold-DT_MDL)
    # Briefly retain a corroborated right neighbor while the outer paint flickers.
    yellow_left = yellow_context and geometry[1] >= .20 and self.right_neighbor_hold > 0.
    center_shift = self.center_recovery.update(
      self.narrow_road_model, CS, path_xyz, self.lane_center_curvature, lane_center_offset,
      enabled=(laneline_active and self.lane_position_ready and self.narrow_right_ready and
               self.lane_change_multiplier>.5 and
               (middle_lane or yellow_left or self.lane_position_class in ('middle','left_open') or middle_geometry) and
               self.narrow_right_shift == 0.),
      middle_lane=middle_lane, yellow_left=yellow_left, left_scale=1.-self.straight_manual_weight)
    center_shift += self._straight_left_recovery(CS, path_xyz, corridor, center_shift)
    path_xyz[:,1] += center_shift
    self.extended_lane_offset = self._extended_preference(CS, path_xyz, excess)
    path_xyz[:, 1] += self.extended_lane_offset
    center_shift += self.extended_lane_offset
    self._update_left_tracking(CS, path_xyz, corridor, center_shift)
    self.offset_total = (self._road_bias_filter.x + position_offset - self.applied_near_left_offset
                         + max(0., lane_center_offset) + self.narrow_right_shift + self.boundary_shift + center_shift)


  def calculate_plan_yaw_and_yaw_rate(self, path_xyz):
    points = path_xyz[:, :2]
    count = len(points)
    if count < 3 or np.allclose(points, points[0]):
      return np.zeros(count), np.zeros(count)

    longitudinal_step, lateral_step = np.diff(points, axis=0).T
    repeated_point = (longitudinal_step == 0) & (lateral_step == 0)
    safe_dx, safe_dy = longitudinal_step.copy(), lateral_step.copy()
    safe_dx[repeated_point], safe_dy[repeated_point] = 1e-4, 0.0
    segment_headings = np.arctan2(safe_dy, safe_dx)
    headings = np.unwrap(np.pad(segment_headings, (0, 1), mode='edge'))
    slope = np.diff(headings) / np.clip(longitudinal_step, 1e-4, None)
    # KYD: the legacy reference repeats its last rate then adds a terminal zero.
    rates = np.concatenate((slope, [slope[-1], 0.0]))
    return (headings if np.isfinite(headings).all() else np.zeros_like(headings),
            rates if np.isfinite(rates).all() else np.zeros_like(rates))
