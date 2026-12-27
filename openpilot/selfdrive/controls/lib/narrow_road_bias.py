"""Bounded right preference for a confirmed narrow rightmost driving corridor.

The opposing side may be on the left: one-way lane count and line colour alone
are not used as evidence. Camera calibration and global Params are unchanged.
"""
import math
import numpy as np

from openpilot.selfdrive.controls.lib.single_lane_reference import SingleLaneReference


class NarrowRoadBias:
  def __init__(self):
    self.confirm = 0.
    self.missing = 0.
    self.shift = 0.

  def reset(self):
    self.confirm = self.missing = self.shift = 0.
    return 0.

  def update(self, model, cs, base_path, curvature, requested_shift, *, enabled, dt=.05):
    if not enabled or model is None:
      return self.reset()
    values=(cs.vEgo, curvature, requested_shift, dt)
    if (not all(math.isfinite(v) for v in values) or
        not 0. < dt <= .2 or not 2. <= cs.vEgo <= 60./3.6 or
        cs.leftBlinker or cs.rightBlinker or getattr(cs,'steeringPressed',False) or
        len(model.laneLines)<4 or len(model.laneLineProbs)<4 or len(model.laneLineStds)<4 or
        getattr(model.meta,'laneChangeState',0) != 0 or getattr(model.meta,'desire',0) != 0):
      return self.reset()
    # Cap'n Proto list readers accept integer indices, not Python slices.
    left,right=model.laneLines[1],model.laneLines[2]
    x=np.asarray(right.x,dtype=float);rx=np.asarray(right.y,dtype=float)
    lx=np.asarray(left.x,dtype=float);ly=np.asarray(left.y,dtype=float)
    scalars=(model.meta.laneWidthRight,model.laneLineProbs[1],model.laneLineProbs[2],
             model.laneLineProbs[3],model.laneLineStds[1],model.laneLineStds[2])
    if (not all(math.isfinite(v) for v in scalars) or len(x)<3 or len(x)!=len(rx) or len(lx)!=len(ly) or len(lx)<3 or
        not all(np.all(np.isfinite(a)) for a in (x,rx,lx,ly,base_path)) or
        not np.all(np.diff(x)>0.) or not np.all(np.diff(lx)>0.)):
      return self.reset()
    near=(x>=0.) & (x<=15.)
    width=float(np.median(rx[near]-np.interp(x[near],lx,ly))) if np.any(near) else 0.
    right_space=model.meta.laneWidthRight
    outer_right=model.laneLineProbs[3]
    context=(2.6<width<3.3 and 0.<=right_space<2.2 and 0.<=outer_right<.15 and
             model.laneLineProbs[1]>.2 and model.laneLineProbs[2]>.2)
    # Confirm context over time: a brief probability dip on zigzag markings
    # must not erase an otherwise stable corridor. Explicit neighboring-lane
    # evidence, a wide lane, or a full second without support clears it.
    if width>=3.5 or (right_space>=2.6 and outer_right>=.15) or outer_right>=.3:
      return self.reset()
    self.missing=0. if context else self.missing+dt
    self.confirm=max(0.,min(2.,self.confirm+(dt if context else -.5*dt)))
    if self.missing>1.:
      return self.reset()
    reliable=(model.laneLineProbs[1]>.3 and model.laneLineProbs[2]>.4 and
              0.<=model.laneLineStds[1]<.6 and 0.<=model.laneLineStds[2]<.45 and
              (model.laneLineStds[1]<.45 or
               (model.laneLineProbs[2]>.65 and model.laneLineStds[2]<.25)))
    target=0.;room=None
    future=(base_path[:,0]>=0.) & (base_path[:,0]<=min(15.,cs.vEgo+3.))
    if reliable and np.count_nonzero(future)>=3:
      px=base_path[future,0]
      right_bound=np.interp(px,x,rx)
      # Keep extra room for lane uncertainty; a trusted road edge can only reduce it.
      margin=1.25+.3*model.laneLineStds[2]
      if (len(model.roadEdges)>=2 and len(model.roadEdgeStds)>=2 and
          math.isfinite(model.roadEdgeStds[1]) and 0.<=model.roadEdgeStds[1]<.6):
        edge=model.roadEdges[1];ex=np.asarray(edge.x);ey=np.asarray(edge.y)
        if len(ex)==len(ey) and len(ex)>2 and np.all(np.isfinite(ex)) and np.all(np.isfinite(ey)) and np.all(np.diff(ex)>0.):
          right_bound=np.minimum(right_bound,np.interp(px,ex,ey)-.4*model.roadEdgeStds[1])
      room=max(0.,float(np.min(right_bound-margin-base_path[future,1])))
      if self.confirm>=1.:
        curve_factor=float(np.interp(abs(curvature),[.0015,.005],[1.,0.]))
        width_factor=float(np.interp(width,[2.6,2.75,3.1,3.3],[0.,1.,1.,0.]))
        # Aim relative to the corridor centre, rather than stacking a small
        # right correction on top of the camera/left-preference offsets.
        close = future & (base_path[:,0] <= 5.)
        if np.count_nonzero(close) < 3:
          close = future
        cx = base_path[close,0]
        centre = (np.interp(cx,lx,ly)+np.interp(cx,x,rx))*.5
        preference = min(.04,max(0.,requested_shift))
        error = float(np.median(centre + preference - base_path[close,1]))
        target = min(.12,max(0.,error))*curve_factor*width_factor if requested_shift>0. else 0.
        # Do not add right preference when the vehicle is already right of
        # the observed corridor centre. Boundary protection remains separate.
        if float((ly[0]+rx[0])*.5) < -.10:
          self.shift = 0.
          target = 0.
        target=min(target,room)
    rate=.025 if target>self.shift else .03
    self.shift+=float(np.clip(target-self.shift,-rate*dt,rate*dt))
    if room is not None:self.shift=min(self.shift,room)
    return self.shift


class LaneBoundaryGuard:
  """Small path translation only when both near lane boundaries are reliable."""
  def __init__(self):
    self.shift = 0.

  def update(self, model, cs, path, *, enabled, dt=.05):
    def reset():
      self.shift = 0.
      return 0.
    if (not enabled or model is None or not math.isfinite(cs.vEgo) or cs.vEgo < 2. or
        not math.isfinite(dt) or not 0. < dt <= .2 or
        cs.leftBlinker or cs.rightBlinker or getattr(cs,'steeringPressed',False) or
        getattr(model.meta,'laneChangeState',0) != 0 or getattr(model.meta,'desire',0) != 0 or
        len(model.laneLines)<3 or len(model.laneLineProbs)<3 or len(model.laneLineStds)<3):
      return reset()
    # A strong left boundary can protect a low-speed corridor even when
    # the opposite lane estimate is moderately uncertain. Never infer room
    # from that lane alone: a finite right road edge must also support it.
    one_sided = (cs.vEgo <= 60./3.6 and
                 all(math.isfinite(v) for v in (model.laneLineProbs[1], model.laneLineProbs[2],
                     model.laneLineStds[1], model.laneLineStds[2])) and
                 model.laneLineProbs[1] > .9 and 0. <= model.laneLineStds[1] < .15 and
                 model.laneLineProbs[2] > .7 and .25 <= model.laneLineStds[2] < .35 and
                 len(model.roadEdges) >= 2 and len(model.roadEdgeStds) >= 2 and
                 math.isfinite(model.roadEdgeStds[1]) and 0. <= model.roadEdgeStds[1] < 1.)
    if not one_sided and not all(math.isfinite(model.laneLineProbs[i]) and model.laneLineProbs[i]>.6 and
               math.isfinite(model.laneLineStds[i]) and 0.<=model.laneLineStds[i]<.25 for i in (1,2)):
      return reset()
    if path.ndim != 2 or path.shape[1]<2 or not np.all(np.isfinite(path)):
      return reset()
    future=(path[:,0]>=0.) & (path[:,0]<=min(15.,cs.vEgo+3.))
    if np.count_nonzero(future)<3:
      return reset()
    bounds=[]
    for i in (1,2):
      line=model.laneLines[i];x=np.asarray(line.x);y=np.asarray(line.y)
      if (len(x)<3 or len(x)!=len(y) or not np.all(np.isfinite(x)) or
          not np.all(np.isfinite(y)) or not np.all(np.diff(x)>0.)):
        return reset()
      bounds.append(np.interp(path[future,0],x,y))
    left,right=bounds
    width=right-left
    if not np.all((width>2.5)&(width<(4.8 if one_sided else 3.8))):
      return reset()
    low=float(np.max(left+1.10+.3*model.laneLineStds[1]-path[future,1]))
    high=float(np.min(right-1.10-.3*model.laneLineStds[2]-path[future,1]))
    if one_sided:
      edge = model.roadEdges[1]
      ex, ey = np.asarray(edge.x), np.asarray(edge.y)
      if (len(ex)<3 or len(ex)!=len(ey) or not np.all(np.isfinite(ex)) or
          not np.all(np.isfinite(ey)) or not np.all(np.diff(ex)>0.)):
        return reset()
      edge_room = np.interp(path[future,0], ex, ey)-1.35-.4*model.roadEdgeStds[1]-path[future,1]
      high = min(high, float(np.min(edge_room)))
      # This fallback only moves away from the trusted left boundary.
      low = max(0., low)
    if low>high:
      return reset()
    target=float(np.clip(np.clip(0.,low,high),0. if one_sided else -.12,.08 if one_sided else .12))
    # Never retain a correction toward a newly observed boundary.
    self.shift=float(np.clip(self.shift,min(0.,low),max(0.,high)))
    rate = .03 if one_sided else .10
    self.shift+=float(np.clip(target-self.shift,-rate*dt,rate*dt))
    return self.shift


class LaneCenterRecovery:
  """Restore lane position gradually when the observed displacement persists."""
  def __init__(self):
    self.shift = self.confirm = self.wide_divider_time = 0.
    self.direction = 0.

  @staticmethod
  def _has_wide_divider_geometry(model, cs, stations, left, right):
    # KYD: A separated outer marking is a geometry hint, not a painted-buffer classifier.
    if (not 20 <= getattr(cs, 'leftLaneLine', 0) < 30 or
        not 10 <= getattr(cs, 'rightLaneLine', 0) < 20 or getattr(cs, 'leftBlindspot', False) or
        min(len(model.laneLines), len(model.laneLineProbs), len(model.laneLineStds)) < 4):
      return False
    if not (.55 <= model.laneLineProbs[0] <= 1. and 0. <= model.laneLineStds[0] < .65 and
            .65 <= model.laneLineProbs[3] <= 1. and 0. <= model.laneLineStds[3] < .45):
      return False
    try:
      outer_left = SingleLaneReference.samples(model.laneLines[0], stations)
      outer_right = SingleLaneReference.samples(model.laneLines[3], stations)
    except (AttributeError, TypeError, ValueError):
      return False
    left_space, right_space = left-outer_left, outer_right-right
    return (np.all((left_space >= 2.65) & (left_space <= 4.2)) and np.ptp(left_space) < .45 and
            np.all((right_space >= 2.2) & (right_space <= 4.2)) and np.ptp(right_space) < .45)

  def update(self, model, cs, path, curvature, preference, *, enabled, middle_lane=False, yellow_left=False, left_scale=1., dt=.05):
    def reset():
      self.shift = self.confirm = self.direction = self.wide_divider_time = 0.
      return 0.
    speed_limit = (80. if middle_lane else 60.) / 3.6
    if (not enabled or model is None or not all(math.isfinite(v) for v in
        (cs.vEgo, curvature, preference, dt)) or not 0.<dt<=.2 or
        not 2.<cs.vEgo<=speed_limit or (not middle_lane and preference>=-.005) or abs(curvature)>=.005 or
        cs.leftBlinker or cs.rightBlinker or cs.steeringPressed or
        getattr(model.meta,'desire',0)!=0 or getattr(model.meta,'laneChangeState',0)!=0 or
        len(model.laneLines)<3 or len(model.laneLineProbs)<3 or len(model.laneLineStds)<3):
      return reset()
    probability = .85 if yellow_left else .8
    std_limit = .24 if yellow_left else .18
    if not all(math.isfinite(model.laneLineProbs[i]) and model.laneLineProbs[i]>probability and
               math.isfinite(model.laneLineStds[i]) and 0.<=model.laneLineStds[i]<std_limit for i in (1,2)):
      return reset()
    if path.ndim!=2 or path.shape[1]<2 or not np.all(np.isfinite(path)):
      return reset()
    horizon = min(15., cs.vEgo+3.) if yellow_left else min(10., cs.vEgo)
    near=(path[:,0]>=0.) & (path[:,0]<=horizon)
    if np.count_nonzero(near)<3:
      return reset()
    bounds=[]
    for i in (1,2):
      line=model.laneLines[i];x=np.asarray(line.x);y=np.asarray(line.y)
      if (len(x)<3 or len(x)!=len(y) or not np.all(np.isfinite(x)) or
          not np.all(np.isfinite(y)) or not np.all(np.diff(x)>0.) or
          x[0]>0. or x[-1]<np.max(path[near,0])):
        return reset()
      bounds.append((float(np.interp(0.,x,y)),np.interp(path[near,0],x,y)))
    left,right=bounds
    width=right[1]-left[1]
    minimum_width = 2.65 if yellow_left else 2.8
    if not np.all((width>minimum_width)&(width<3.8)):
      return reset()
    # Do not invent a preference in a rightmost or single-lane corridor;
    # those contexts are excluded by the caller as well.
    error=-(left[0]+right[0])*.5
    direction = np.sign(error) if middle_lane else 1.
    if direction != self.direction:
      self.confirm = 0.
      self.direction = direction
    minimum_error = .10 if yellow_left else .04
    self.confirm = min(1.,self.confirm+dt) if error*direction>minimum_error else 0.
    wide_divider = yellow_left and abs(curvature) < .0035 and self._has_wide_divider_geometry(
      model, cs, path[near,0], left[1], right[1])
    self.wide_divider_time = min(1.0, self.wide_divider_time+dt) if wide_divider else 0.
    target=0.
    if self.confirm>=.5:
      fade=float(np.interp(abs(curvature),[.002,.005],[1.,0.]))
      if middle_lane:
        fade *= float(np.interp(cs.vEgo*3.6, [70., 80.], [1., 0.]))
      if yellow_left:
        recovery_error = error-minimum_error
        fade = float(np.interp(abs(curvature), [.0018,.0035],[1.,0.]))
      else:
        recovery_error = abs(error)-minimum_error if middle_lane else error+abs(preference)-.03
      limit = .05 if yellow_left else .06
      if self.wide_divider_time >= .5:
        # Build a modest extra return toward centre within the existing yellow-line bounds.
        limit += .04
      target=-direction*min(limit,max(0.,recovery_error))*fade
      # Blend before rate limiting so changing curvature cannot expose
      # a stored correction already covered by the straight preference.
      if target < 0.:
        target *= left_scale
    # The complete existing desired path, including all offsets, must have room.
    left_bound = left[1]+1.25+.3*model.laneLineStds[1]
    if yellow_left:
      left_bound = np.maximum(left_bound+.025, .5*(left[1]+right[1])-.10)
      if len(model.roadEdgeStds) and 0. <= model.roadEdgeStds[0] < .6:
        try:
          edge = SingleLaneReference.samples(model.roadEdges[0], path[near,0])
          left_bound = np.maximum(left_bound, edge+1.25+.4*model.roadEdgeStds[0])
        except (AttributeError, IndexError, TypeError, ValueError):
          return reset()
    low=float(np.max(left_bound-path[near,1]))
    high=float(np.min(right[1]-1.25-.3*model.laneLineStds[2]-path[near,1]))
    if low>high:
      return reset()
    target=float(np.clip(target,min(0.,low),max(0.,high)))
    self.shift=float(np.clip(self.shift,min(0.,low),max(0.,high)))
    build_rate = .06 if self.wide_divider_time >= .5 else .03 if middle_lane or yellow_left else .01
    rate = build_rate if abs(target)>abs(self.shift) else .02
    self.shift+=float(np.clip(target-self.shift,-rate*dt,rate*dt))
    return self.shift
