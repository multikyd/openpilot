"""A bounded right preference from a painted centre line and verified right clearance."""
import math
import numpy as np


class SingleLaneReference:
  def __init__(self):
    self.reset()

  def reset(self):
    self.stamp = self.yellow_stamp = self.width_stamp = self.context_stamp = self.left_stamp = None
    self.width = None
    self.right_paint_stamp = self.outer_stamp = None
    self.confirm = self.shift = self.room = 0.
    self.model_recovery = self.recovery_candidate = 0.
    self.supported = self.outer_line_hold = self.returning_right = self.straight = False
    self.outer_weight = 0.
    self.resume_shift = 0.
    self.reason = 'off'
    self.stations = self.target_y = self.bound_margin = None

  @staticmethod
  def samples(line, stations, *, allow_stop_tail=False):
    x, y = np.asarray(line.x, dtype=float), np.asarray(line.y, dtype=float)
    if (len(x) < 8 or len(x) != len(y) or not np.all(np.isfinite(x)) or
        not np.all(np.isfinite(y)) or x[0] > .5):
      raise ValueError('invalid local geometry')
    if allow_stop_tail:
      # A stopping prediction can repeat or retreat beyond the local horizon.
      # Use the first pass through the horizon and validate its forward order.
      reach = np.flatnonzero(x >= stations[-1])
      if not len(reach):
        raise ValueError('invalid local geometry')
      end = int(reach[0])+1
      x, y = x[:end], y[:end]
    if np.any(np.diff(x) <= 0.) or x[-1] < stations[-1]:
      raise ValueError('invalid local geometry')
    return np.interp(stations, x, y)

  def update(self, model, cs, curvature, stamp, now, *, enabled, path=None, model_mode=False):
    dt = .05
    try:
      if (not enabled or not all(math.isfinite(v) for v in (stamp, now, curvature, cs.vEgo)) or
          not 0. <= now-stamp <= .2 or not 2. <= cs.vEgo <= 60./3.6 or
          abs(curvature) >= .0125 or abs(curvature)*cs.vEgo**2 >= 1.2 or
          cs.steeringPressed or cs.leftBlinker or cs.rightBlinker or getattr(cs, 'rightBlindspot', False) or
          str(model.meta.desire) not in ('none', '0') or str(model.meta.laneChangeState) not in ('off', '0')):
        self.reset()
        return 0.
      if stamp == self.stamp:
        return self.shift
      dt = .05 if self.stamp is None else stamp-self.stamp
      if not .015 <= dt <= .15:
        self.reset()
        dt = .05
      self.stamp = stamp
      previous_recovery = self.recovery_candidate
      prior_shift = self.resume_shift
      self.resume_shift = 0.
      self.outer_weight = 0.
      self.model_recovery = self.recovery_candidate = 0.
      self.supported = self.outer_line_hold = self.returning_right = self.straight = False
      probs, stds = list(model.laneLineProbs), list(model.laneLineStds)
      space, edge_std = float(model.meta.laneWidthRight), float(model.roadEdgeStds[1])
      if (len(probs) != 4 or len(stds) != 4 or
          not all(math.isfinite(v) for v in (*probs, *stds, space, edge_std)) or
          any(not 0. <= p <= 1. for p in probs) or any(s < 0. for s in stds) or
          space < 0. or space >= (2.5 if model_mode else 1.8) or probs[3] >= .25):
        raise ValueError('right neighbor or invalid confidence')
      # An isolated outer marking can flicker on approach to striped bumps.
      # Only an established, still visible single lane can bridge that signal.
      outer_spike = probs[3] >= .15
      # A dip just below the threshold must not keep restarting the timer.
      if not model_mode or probs[3] < .10:
        self.outer_stamp = None
      if outer_spike and not (model_mode and (self.outer_stamp is None or stamp-self.outer_stamp <= .25) and
                              self.confirm >= .3 and self.shift > 0. and self.context_stamp is not None and
                              0. < stamp-self.context_stamp <= .25 and
                              min(probs[1:3]) >= .85 and stds[1] < .30 and stds[2] < .25):
        raise ValueError('right neighbor or invalid confidence')
      stations = np.linspace(0., max(6., min(12., cs.vEgo+2.)), 9)
      left = self.samples(model.laneLines[1], stations)
      right = self.samples(model.laneLines[2], stations)
      predicted = (self.samples(model.position, stations, allow_stop_tail=True) if path is None
                   else np.interp(stations, path[:,0], path[:,1]))
      edge = self.samples(model.roadEdges[1], stations)
      if not np.all(np.isfinite(predicted)) or abs(predicted[0]) > .8:
        raise ValueError('invalid path')
      strong_left = probs[1] >= (.6 if model_mode else .65) and stds[1] < .3
      if strong_left and not outer_spike:
        self.left_stamp = stamp
      recent_left = self.left_stamp is not None and 0. <= stamp-self.left_stamp <= .75
      maintained_left = recent_left and probs[1] >= .55 and stds[1] < .45
      strong_left = strong_left or maintained_left
      yellow = 20 <= getattr(cs, 'leftLaneLine', 0) < 30
      # Opposing lanes/road edge on the left do not count as same-direction lanes.
      if yellow and strong_left and not outer_spike:
        self.yellow_stamp = stamp
      recent_yellow = self.yellow_stamp is not None and 0. <= stamp-self.yellow_stamp <= 2.
      width = right-left
      near_width = width[stations <= 5.]
      strong_right = probs[2] >= .65 and stds[2] < .3
      # A painted, moderately confident right line may maintain a previously
      # verified width when the independent road edge and left line agree.
      painted_right = 10 <= getattr(cs, 'rightLaneLine', 0) < 30
      if painted_right and not outer_spike:
        self.right_paint_stamp = stamp
      if model_mode and self.right_paint_stamp is not None:
        painted_right = painted_right or 0. <= stamp-self.right_paint_stamp <= 2.
      recent_width = self.width_stamp is not None and 0. <= stamp-self.width_stamp <= 5.
      maintained_right = (recent_width and recent_yellow and strong_left and painted_right and
                          probs[2] >= .25 and stds[2] < .4 and 0. <= edge_std < (1.2 if model_mode else .6) and
                          np.max(np.abs(near_width-self.width)) < .2)
      # KYD: yellow centre line plus an independent edge can corroborate
      # faded paint without needing an earlier high-confidence right line.
      edge_supported_right = (model_mode and yellow and strong_left and painted_right and
                              probs[2] >= .25 and stds[2] < .4 and edge_std < 1.2 and
                              np.max(np.abs(edge-right)) < 2.8 and
                              np.all((near_width > 2.5) & (near_width < 3.5)))
      strong_right = strong_right or maintained_right or edge_supported_right
      if (not outer_spike and strong_left and strong_right and
          np.all((near_width > 2.2) & (near_width < 3.5)) and np.ptp(near_width) < .4):
        self.width = float(np.median(near_width))
        self.width_stamp = stamp
      recent_width = self.width_stamp is not None and 0. <= stamp-self.width_stamp <= 5.
      edge_gap = edge - right
      painted_shoulder = (model_mode and yellow and 20 <= getattr(cs, 'rightLaneLine', 0) < 30 and
                          space < 1.2 and 0. <= edge_std <= .45 and np.all((edge_gap >= .20) & (edge_gap <= .90)))
      stable_right = (painted_shoulder and strong_right and probs[2] >= .65 and stds[2] < .25 and abs(curvature) < .004)
      if not (strong_left and recent_yellow and recent_width and 0. <= edge_std < (1.2 if model_mode and recent_width else .8)):
        # Keep a decaying preference, never steering or clearance, while only
        # the centre marking is briefly uncertain and the right side is stable.
        if (not strong_left and stable_right and self.confirm >= .3 and recent_width and
            self.context_stamp is not None and 0. < stamp-self.context_stamp <= .30):
          self.resume_shift = max(0., min(.08, max(self.shift, prior_shift))-.08*dt)
        raise ValueError('missing centre line, recent width or right edge')
      corridor_right = np.minimum(right, edge) if model_mode and strong_right else edge
      left_too_close = left[0] >= -.3 if model_mode else np.any(left >= -.3)
      if left_too_close or np.any(corridor_right-left < 2.2) or np.any(corridor_right-left > 4.8):
        raise ValueError('invalid corridor')
      # Anchor a brief right-line dropout to the recent confirmed width, never to an untrusted line.
      reference_right = right if strong_right else left+self.width
      margin = 1.20 + .25*(stds[2] if strong_right else .3)
      # KYD: A separately tracked road edge preserves curb clearance while a
      # visible painted shoulder permits a little more room from the centre line.
      verified_shoulder = (painted_shoulder and strong_right and probs[1] >= .85 and stds[1] < .25 and
                           probs[2] >= .55 and stds[2] < .25)
      paint_margin = margin - (.07 if verified_shoulder else 0.)
      bound_margin = np.minimum(reference_right-paint_margin, edge-.25*edge_std-margin)
      room = self.room = max(0., float(np.min(bound_margin-predicted)))
      centre = (left+reference_right)*.5
      offset = .12 if model_mode else .06
      self.stations, self.target_y, self.bound_margin = stations, centre+offset, bound_margin
      narrow = model_mode and np.all((width > 2.2) & (width < 3.0)) and np.ptp(width) < .30
      self.straight = (narrow and strong_right and yellow and 20 <= getattr(cs, 'rightLaneLine', 0) < 30 and
                       0. < centre[0] < .25 and abs(centre[-1]-centre[0]) < .10 and
                       space < 1.2 and 0. <= edge_std < .50 and abs(curvature) < .003 and
                       min(probs[1:3]) >= .75 and max(stds[1:3]) < .40 and
                       np.all((edge_gap >= .20) & (edge_gap <= 1.0)) and
                       np.max(np.abs(centre-np.linspace(centre[0], centre[-1], len(centre)))) < .01)
      # Reduce extra assist gradually as the outer marking gains confidence.
      if self.straight and verified_shoulder:
        self.outer_weight = float(np.interp(probs[3], [.06, .15], [0., 1.]))
      if outer_spike:
        if (not painted_shoulder or not self.straight or np.max(np.abs(width-self.width)) >= .2):
          raise ValueError('right neighbor or invalid confidence')
        # The normal bounds above still apply. A flicker cannot renew the
        # confirmation timer, start a new shift or strengthen the last one.
        self.shift = max(0., min(self.shift-.08*dt, room, float(np.min(centre-predicted))+.04, .04))
        if self.outer_stamp is None:
          self.outer_stamp = stamp
        self.supported = self.outer_line_hold = True
        self.reason = 'single outer hold'
        return self.shift
      near = stations <= 5.
      error = min(float(centre[0]+offset), float(np.median(centre[near]+offset-predicted[near])))
      self.context_stamp = stamp
      self.confirm = min(1., self.confirm+dt)
      target = min(.25, max(0., error), room) if self.confirm >= .3 else 0.
      target *= float(np.interp(abs(curvature), [.004, .0125], [1., 0.]))
      # In model mode a second filter limits the acceleration after the normal
      # preference ramp. Recover sustained left displacement through that filter
      # only while both the vehicle and the whole preview remain left of centre.
      if (model_mode and yellow and strong_right and 10 <= getattr(cs, 'rightLaneLine', 0) < 30 and
          probs[1] >= .75 and stds[1] < .30 and probs[2] >= .60 and stds[2] < .25 and
          space < 1.2 and edge_std < .5 and abs(curvature) < .004 and narrow and
          np.all((edge_gap >= -.1) & (edge_gap <= 1.2))):
        deviation = min(float(centre[0]), float(np.median(centre[near]-predicted[near])))
        self.recovery_candidate = max(0., min(target, deviation-.10, float(np.min(centre-predicted)), .09))
      # Revalidate both sides on two fresh frames before using this preference.
      if prior_shift > 0. and stable_right and narrow and probs[1] >= .65 and stds[1] < .4:
        self.resume_shift = max(0., min(prior_shift-.08*dt, target, float(centre[0]), float(np.min(centre-predicted))))
        self.recovery_candidate = max(self.recovery_candidate, self.resume_shift)
      self.model_recovery = min(previous_recovery, self.recovery_candidate)
      # On a narrow straight, count the model's own rightward return toward
      # the preference. Do not stack the full assist on a changing model path.
      self.returning_right = self.straight and curvature > 0. and predicted[-1] > predicted[0]
      rise_rate = .055 if verified_shoulder else .04
      self.shift += float(np.clip(target-self.shift, -.08*dt, rise_rate*dt))
      self.shift = min(self.shift, room)
      self.supported = self.confirm >= .3
      self.reason = 'single tracking' if strong_right else 'single width hold'
      return self.shift
    except (AttributeError, IndexError, TypeError, ValueError) as exc:
      # Do not retain steering into uncertain roadside space.
      retain_context = (str(exc) == 'missing centre line, recent width or right edge' and
                        self.context_stamp is not None and 0. <= stamp-self.context_stamp <= 2. and
                        self.width_stamp is not None and 0. <= stamp-self.width_stamp <= 5. and
                        self.yellow_stamp is not None and 0. <= stamp-self.yellow_stamp <= 2.)
      self.confirm = max(0., self.confirm-.5*dt) if retain_context else 0.
      self.shift = self.room = 0.
      self.straight = False
      self.supported = False
      self.reason = str(exc)
      return 0.

  def for_path(self, path):
    """Apply the same reference to a calibrated lane path without stacking offsets."""
    if not self.supported:
      return 0.
    try:
      path = np.asarray(path, dtype=float)
      if (path.ndim != 2 or path.shape[1] < 2 or len(path) < 3 or
          not np.all(np.isfinite(path)) or np.any(np.diff(path[:,0]) <= 0.) or
          path[0,0] > .5 or path[-1,0] < self.stations[-1]):
        return 0.
      predicted = np.interp(self.stations, path[:,0], path[:,1])
      near = self.stations <= 5.
      error = float(np.median(self.target_y[near]-predicted[near]))
      room = float(np.min(self.bound_margin-predicted))
      return max(0., min(self.shift, error, room))
    except (IndexError, TypeError, ValueError):
      return 0.
