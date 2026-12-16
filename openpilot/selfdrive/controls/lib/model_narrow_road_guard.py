"""Translate a confirmed narrow-right path preference into bounded model steering.

This uses model geometry, not a claim that curbs, pedestrians or parked cars have
been classified. The existing boundary guard and final steering limits remain.
"""
import math
from types import SimpleNamespace

import numpy as np
from openpilot.selfdrive.controls.lib.single_lane_reference import SingleLaneReference


class ModelNarrowRoadGuard:
  def __init__(self):
    self.bias = SimpleNamespace(shift=0., confirm=0.)
    self.single_lane = SingleLaneReference()
    self.reset()

  def reset(self, reason='off', reset_reference=True):
    if reset_reference:
      self.single_lane.reset()
    self.bias.shift = self.bias.confirm = 0.
    self.stamp = self.reliable_stamp = self.geometry = None
    self.accel = 0.
    self.steady_stamp = None
    self.steady_shift = 0.
    self.steady_seen = False
    self.straight_confirm = self.straight_strength = self.straight_curvature = 0.
    self.reason = reason

  @property
  def active(self):
    return self.accel > 1e-5 or self.bias.shift > 1e-5 or self.straight_strength > 1e-5

  def result(self, curvature, guarded, speed):
    # An existing leftward boundary correction vetoes the right preference.
    if guarded < curvature - 1e-6:
      self.reset('boundary veto')
      return guarded
    # Blend from the existing command to avoid a step when the reference engages.
    baseline = max(guarded, curvature+self.accel/max(speed, 2.)**2)
    if self.straight_strength > 1e-5 and guarded <= curvature+1e-6:
      delta = float(np.clip(self.straight_curvature-baseline, -.002, .002))
      return baseline+self.straight_strength*delta
    return baseline

  @staticmethod
  def samples(line, stations):
    x, y = np.asarray(line.x, dtype=float), np.asarray(line.y, dtype=float)
    if (len(x) < 8 or len(x) != len(y) or not np.all(np.isfinite(x)) or
        not np.all(np.isfinite(y)) or not np.all(np.diff(x) > 0.) or
        x[0] > .5 or x[-1] < stations[-1]):
      raise ValueError('incomplete corridor')
    return np.interp(stations, x, y)

  def _update_straight_reference(self, model, cs, curvature, dt, stations, left, right, edge, path,
                                 probs, stds, edge_std, space, jumping):
    center = .5*(left+right)
    width = right-left
    target = center+.04
    straight_geometry = (1.4 <= cs.vEgo < 8.5 and abs(curvature) < .004 and
                         2.65 <= np.min(width) and np.max(width) <= 3.6 and np.ptp(width) <= .35 and
                         np.max(np.abs(center-np.linspace(center[0], center[-1], len(center)))) < .035 and
                         np.max(np.abs(path-center)) < .32 and edge_std < .6 and
                         np.min(edge-right) >= -.12 and np.max(edge-right) < 1.65 and
                         np.all(target-left >= 1.25+.3*stds[1]) and
                         np.all(np.minimum(right, edge)-target >= 1.25+.3*stds[2]))
    if not straight_geometry:
      self.straight_confirm = self.straight_strength = 0.
      self.straight_curvature = curvature
      return

    rightmost = (10 <= getattr(cs, 'leftLaneLine', 0) < 20 and
                 float(getattr(model.meta, 'laneWidthLeft', 0.)) > 2.2 and
                 space < 1.5 and probs[0] >= .22 and probs[3] < .12 and
                 probs[1] >= .80 and probs[2] >= .60 and stds[1] < .3 and stds[2] < .45)
    supported = rightmost and not jumping
    self.straight_confirm = float(np.clip(self.straight_confirm+(dt if supported else -dt), 0., 1.))
    speed_weight = float(np.interp(cs.vEgo, [1.4, 2.4, 6.5, 8.5], [0., 1., 1., 0.]))
    strength = .65*speed_weight if self.straight_confirm >= .45 else 0.
    self.straight_strength += float(np.clip(strength-self.straight_strength, -.8*dt, .65*dt))
    if supported:
      pursuit = float(np.clip(2.*target[-1]/max(8., stations[-1])**2, -.0015, .0015))
      self.straight_curvature += (1.-math.exp(-dt/.7))*(pursuit-self.straight_curvature)
    if self.straight_strength > 1e-5:
      self.reason = 'steady rightmost straight'

  def _single_lane_target(self, curvature, stamp, speed, lookahead):
    ref = self.single_lane
    if self.steady_stamp is not None and stamp-self.steady_stamp > 1.5:
      self.steady_stamp = None
      self.steady_shift = 0.
    # Keep a bounded lateral preference from the last confirmed straight.
    # Later weak frames cannot extend the window or store a steering angle.
    if ref.outer_line_hold and self.steady_seen and self.steady_stamp is None:
      self.steady_stamp = stamp
      self.steady_shift = min(self.bias.shift, .08)

    gain = 2.*speed**2/lookahead**2
    target = min(.15, gain*max(ref.shift, ref.model_recovery))
    if ref.returning_right:
      target = max(0., target-curvature*speed**2)
    if ref.outer_weight > 0.:
      # Taper the extra right turn when the outer marking is ambiguous.
      cap = max(0., .0005-curvature)*speed**2
      target -= ref.outer_weight*max(0., target-cap)

    # Use the remembered target only against a left request on a straight.
    # Two fresh observations and the current clearance bound the correction.
    if self.steady_shift > 0. and self.steady_seen and ref.straight and curvature < 0.:
      target = max(target, min(.15, -curvature*speed**2, gain*min(ref.room, self.steady_shift)))
    self.steady_seen = ref.straight
    return min(target, self.accel) if ref.outer_line_hold else target

  def update(self, model, cs, curvature, guarded, stamp, now, *, enabled, actuator_delay=.4):
    try:
      valid = (enabled and all(math.isfinite(v) for v in
               (curvature, guarded, stamp, now, cs.vEgo, actuator_delay)) and
               0. <= now-stamp <= .2 and 1.4 <= cs.vEgo <= 60./3.6 and
               abs(curvature) < .0125 and abs(curvature)*cs.vEgo**2 < 1.2 and not cs.steeringPressed and
               not cs.leftBlinker and not cs.rightBlinker and not getattr(cs, 'rightBlindspot', False) and
               str(model.meta.desire) in ('none', '0') and
               str(model.meta.laneChangeState) in ('off', '0'))
    except (AttributeError, TypeError, ValueError):
      valid = False
    if not valid or guarded < curvature - 1e-6:
      self.reset('gated')
      return guarded
    if stamp == self.stamp:
      return self.result(curvature, guarded, cs.vEgo)
    dt = .05 if self.stamp is None else stamp-self.stamp
    if not .015 <= dt <= .15:
      self.reset()
      dt = .05
    self.stamp = stamp
    single_shift = self.single_lane.update(model, cs, curvature, stamp, now, enabled=enabled, model_mode=True)
    if self.single_lane.supported and cs.vEgo >= 2.:
      self.straight_confirm = self.straight_strength = self.straight_curvature = 0.
      lookahead = float(np.clip(cs.vEgo*(np.clip(actuator_delay, .1, .6)+.8), 6., 15.))
      target = self._single_lane_target(curvature, stamp, cs.vEgo, lookahead)
      self.bias.shift = single_shift
      self.bias.confirm = self.single_lane.confirm
      change = (1.-math.exp(-dt/.5))*(target-self.accel)
      self.accel += float(np.clip(change, -.15*dt, .15*dt))
      self.accel = min(self.accel, 2.*self.single_lane.room*cs.vEgo**2/lookahead**2)
      self.reason = self.single_lane.reason
      return self.result(curvature, guarded, cs.vEgo)
    self.steady_seen = False
    try:
      probs = np.asarray(model.laneLineProbs, dtype=float)
      stds = np.asarray(model.laneLineStds, dtype=float)
      space = float(model.meta.laneWidthRight)
      if (len(probs) < 4 or len(stds) < 4 or not np.all(np.isfinite([*probs, *stds, space])) or
          np.any(probs < 0.) or np.any(probs > 1.) or np.any(stds < 0.) or space < 0.):
        raise ValueError('invalid confidence')
      lookahead = float(np.clip(cs.vEgo*(np.clip(actuator_delay, .1, .6)+.8), 6., 15.))
      stations = np.linspace(0., max(lookahead, min(15., cs.vEgo+3.)), 9)
      left = self.samples(model.laneLines[1], stations)
      right = self.samples(model.laneLines[2], stations)
      path_y = self.samples(model.position, stations)
      width = right-left
      min_width = float(np.min(width))
      if min_width <= 2.25 or np.any(width >= 4.2) or np.ptp(width) > .4:
        raise ValueError('not a narrow corridor')
      # An expired outer-line hold must not continue via the generic guard.
      if probs[3] >= .3 or ((space >= 2.6 or self.single_lane.outer_stamp is not None) and probs[3] >= .15):
        raise ValueError('neighbor to the right')
      edge_std = float(model.roadEdgeStds[1])
      if not math.isfinite(edge_std) or not 0. <= edge_std < .75:
        raise ValueError('untrusted road edge')
      edge = self.samples(model.roadEdges[1], stations)-.4*edge_std
      geometry = np.array([left[0], right[0], edge[0]])
      jumping = self.geometry is not None and np.max(np.abs(geometry-self.geometry)) > .18+dt
      # KYD: In a very narrow lane, require two supported lane lines and a
      # separate right road edge before considering a right preference.
      edge_gap = edge-right
      narrow_with_shoulder = (space < 1.2 and probs[3] < .15 and
                              probs[1] > .55 and probs[2] > .5 and stds[1] < .45 and stds[2] < .35 and
                              np.all((edge_gap > .15) & (edge_gap < 1.2)))
      marginal_width = min_width <= 2.5 and not narrow_with_shoulder
      weak_edge = edge_std >= .6
      # On a confirmed rightmost left bend, allow a brief confidence dip to
      # ramp down the existing correction. The current boundaries still cap it.
      rightmost_curve = (abs(curvature) > .00375 and 10 <= getattr(cs, 'leftLaneLine', 0) < 20 and
                         float(getattr(model.meta, 'laneWidthLeft', 0.)) > 2.2 and
                         probs[0] > .3 and probs[3] < .15 and space < 1.2 and
                         min(probs[1], probs[2]) >= .75 and max(stds[1], stds[2]) < .3 and
                         min_width > 2.35 and np.all((edge_gap > -.05) & (edge_gap < 1.2)))
      recenter = rightmost_curve and curvature < 0.
      hold_curve = ((marginal_width or weak_edge) and recenter and self.bias.confirm >= .4 and
                    self.reliable_stamp is not None and 0. <= stamp-self.reliable_stamp <= .35 and not jumping)
      if weak_edge and not hold_curve:
        raise ValueError('untrusted road edge')
      if marginal_width and not hold_curve:
        raise ValueError('not a narrow corridor')
      # KYD: a stable edge can bound the right side when the painted line fades.
      edge_supported = (edge_std < .6 and (probs[2] >= .25 or stds[2] >= .45) and probs[1] > .55 and stds[1] < .6 and
                        space < 2.2 and probs[3] < .15 and
                        np.all(edge-left > 2.5) and np.all(edge-left < 4.2) and
                        np.max(np.abs(edge-right)) < 1.6)
      if edge_supported and (probs[2] < .75 or stds[2] >= .45):
        # A faint line inside a reliable edge must not turn into a false curb.
        # Keep the inferred lane no wider than 3.4 m.
        right = np.minimum(edge, left+3.4)
        width = right-left
      bound = np.minimum(right, edge)
      room = max(0., float(np.min(bound-1.25-.3*stds[2]-path_y)))
      near = stations <= 5.
      center_error = float(np.median((left[near]+right[near])*.5-path_y[near]))
      if recenter:
        room = min(room, max(0., center_error))
      if room <= 0.:
        raise ValueError('no right margin')
      if hold_curve:
        self.straight_confirm = self.straight_strength = self.straight_curvature = 0.
        self.bias.shift = max(0., min(self.bias.shift-.06*dt, room))
        self.accel = max(0., min(self.accel-.075*dt, 2.*room*cs.vEgo**2/lookahead**2))
        self.reason = 'holding rightmost curve'
        return self.result(curvature, guarded, cs.vEgo)
      reliable = (probs[1] > .3 and probs[2] > .4 and stds[1] < .6 and stds[2] < .45 and
                  (stds[1] < .45 or (probs[2] > .65 and stds[2] < .25)))
      reliable = reliable or edge_supported
      if reliable and not jumping:
        context = space < 2.2 and probs[3] < .15 and float(np.median(width)) < 4.2
        self.bias.confirm = min(1.5, self.bias.confirm+dt) if context else max(0., self.bias.confirm-dt)
        target_shift = 0.
        if self.bias.confirm >= .4:
          error = center_error + (0. if recenter else .04)
          curve_fade = float(np.interp(abs(curvature), [.00375, .0125], [1., 0.]))
          width_fade = float(np.interp(float(np.min(width)), [2.5, 2.7, 3.8, 4.2], [0., 1., 1., 0.]))
          if narrow_with_shoulder and float(np.min(width)) < 2.7:
            width_fade = max(width_fade, float(np.interp(min_width, [2.25, 2.5, 2.7], [0., .4, 1.])))
          target_shift = min(.25, max(0., error))*curve_fade*width_fade
        rate = .04
        self.bias.shift += float(np.clip(target_shift-self.bias.shift, -rate*dt, rate*dt))
        self.reliable_stamp, self.geometry = stamp, geometry
      else:
        # Bridge 0.35 s of bumps/probability dips, then release at 6 cm/s.
        if self.reliable_stamp is None or stamp-self.reliable_stamp > .35:
          self.bias.shift = max(0., self.bias.shift-.06*dt)
          self.bias.confirm = 0.
          self.geometry = None
      self.bias.shift = min(self.bias.shift, room)
      fade = float(np.interp(cs.vEgo, [2., 4., 50./3.6, 60./3.6], [0., 1., 1., 0.]))
      target = min(.15, 2.*self.bias.shift*cs.vEgo**2/lookahead**2)*fade
      if not reliable or jumping:
        target = min(target, self.accel)
      change = (1.-math.exp(-dt/.5))*(target-self.accel)
      self.accel += float(np.clip(change, -.15*dt, .15*dt))
      # Freshly reduced clearance wins over smooth release.
      self.accel = min(self.accel, 2.*room*cs.vEgo**2/lookahead**2)
      if self.bias.shift == 0. and self.accel < 1e-5:
        self.accel = 0.
      self.reason = ('tracking' if self.active else 'confirming') if reliable and not jumping else 'holding'
      if cs.vEgo < 2.:
        self.accel = self.bias.shift = 0.
      self._update_straight_reference(model, cs, curvature, dt, stations, left, right, edge, path_y,
                                      probs, stds, edge_std, space, jumping)
    except (AttributeError, IndexError, TypeError, ValueError) as exc:
      self.reset(str(exc), reset_reference=False)
      return guarded
    return self.result(curvature, guarded, cs.vEgo)
