from types import SimpleNamespace as NS
import unittest
import numpy as np

from openpilot.selfdrive.controls.lib.single_lane_reference import SingleLaneReference
from openpilot.selfdrive.controls.lib.model_narrow_road_guard import ModelNarrowRoadGuard


def fixture():
  x = np.linspace(0., 60., 61)
  m = NS(position=NS(x=x,y=x*0),
         laneLines=[NS(x=x,y=x*0+v) for v in (-3.8,-1.05,1.65,2.2)],
         laneLineProbs=[.8,.95,.9,.01], laneLineStds=[.3,.12,.15,.8],
         roadEdges=[NS(x=x,y=x*0-5),NS(x=x,y=x*0+1.9)],roadEdgeStds=[1.,.3],
         meta=NS(laneWidthLeft=2.8,laneWidthRight=.5,desire='none',laneChangeState='off'))
  c=NS(vEgo=8.,leftLaneLine=21,rightLaneLine=24,steeringPressed=False,
       leftBlinker=False,rightBlinker=False,rightBlindspot=False)
  return m,c


class TestSingleLaneReference(unittest.TestCase):
  def setUp(self):
    self.m,self.c=fixture();self.ref=SingleLaneReference();self.t=10.

  def tick(self,n=1,**kwargs):
    values=[]
    for _ in range(n):
      self.t+=.05
      values.append(self.ref.update(self.m,self.c,0.,self.t,self.t,enabled=True,**kwargs))
    return values

  def narrow_two_way_road(self):
    # 2.45 m between the centre line and the right paint. The opposing lane
    # is on the left and does not supply space to the right.
    self.m.laneLines[1].y[:] = -1.03
    self.m.laneLines[2].y[:] = 1.42
    self.m.laneLineStds[1:3] = [.22, .09]
    self.m.roadEdges[1].y[:] = 1.92
    self.m.roadEdgeStds[1] = .34
    self.m.position.y[:] = .01*self.m.position.x

  def test_model_recovers_left_displacement_before_normal_preference_ramps_up(self):
    self.narrow_two_way_road()
    guard = ModelNarrowRoadGuard()
    requests = []
    for _ in range(24):
      self.t += .05
      # controls observes the same model before asking for a command.
      ref = guard.single_lane
      ref.update(self.m, self.c, 0., self.t, self.t, enabled=True, model_mode=True)
      command = guard.update(self.m, self.c, 0., 0., self.t, self.t, enabled=True)
      requests.append(command*self.c.vEgo**2)
      self.assertLessEqual(ref.model_recovery, min(.09, ref.room))
    self.assertEqual(requests[:5], [0.]*5)
    self.assertGreater(requests[-1], .08)
    self.assertGreater(ref.model_recovery, ref.shift)
    self.assertLessEqual(max(requests), .15)
    self.assertLessEqual(max(np.diff(requests)), .15*.05+1e-9)

    # A newly close kerb must override even an established recovery.
    self.m.roadEdges[1].y[5] = 1.20
    self.t += .05
    self.assertEqual(guard.update(self.m, self.c, 0., 0., self.t, self.t, enabled=True), 0.)
    self.assertEqual(ref.model_recovery, 0.)

  def test_recovery_uses_the_smallest_predicted_gap_to_centre(self):
    self.narrow_two_way_road()
    self.m.position.y[:] = .016*self.m.position.x
    self.tick(10, model_mode=True)
    self.assertAlmostEqual(self.ref.model_recovery, .035)
    self.m.position.y[10] = .20
    self.tick(model_mode=True)
    self.assertEqual(self.ref.model_recovery, 0.)

  def test_single_flicker_or_repeated_frame_cannot_build_model_recovery(self):
    self.narrow_two_way_road()
    self.tick(12, model_mode=True)
    self.assertGreater(self.ref.model_recovery, 0.)
    self.m.laneLineProbs[2] = .4
    self.tick(model_mode=True)
    self.m.laneLineProbs[2] = .95
    self.tick(model_mode=True)
    for _ in range(5):
      self.ref.update(self.m, self.c, 0., self.t, self.t, enabled=True, model_mode=True)
    self.assertEqual(self.ref.model_recovery, 0.)
    self.tick(model_mode=True)
    self.assertGreater(self.ref.model_recovery, 0.)

  def test_model_recovery_requires_current_two_way_geometry(self):
    for case in ('lane mode', 'already right', 'adjacent lane', 'left white', 'right lost',
                 'weak paint', 'weak edge', 'wide', 'curve', 'blindspot', 'driver', 'blinker', 'invalid'):
      with self.subTest(case=case):
        self.setUp()
        self.narrow_two_way_road()
        self.tick(10, model_mode=True)
        self.assertGreater(self.ref.model_recovery, 0.)
        if case == 'already right':
          for line in self.m.laneLines + self.m.roadEdges:
            line.y -= .25
        elif case == 'adjacent lane':
          self.m.meta.laneWidthRight = 3.
        elif case == 'left white':
          self.c.leftLaneLine = 11
        elif case == 'right lost':
          self.c.rightLaneLine = 2
        elif case == 'weak paint':
          self.m.laneLineProbs[2] = .4
        elif case == 'weak edge':
          self.m.roadEdgeStds[1] = .6
        elif case == 'wide':
          self.m.laneLines[2].y += .6
          self.m.roadEdges[1].y += .6
        elif case == 'blindspot':
          self.c.rightBlindspot = True
        elif case == 'driver':
          self.c.steeringPressed = True
        elif case == 'blinker':
          self.c.leftBlinker = True
        elif case == 'invalid':
          self.m.laneLines[1].y[0] = np.nan
        self.t += .05
        self.ref.update(self.m, self.c, .005 if case == 'curve' else 0., self.t, self.t,
                        enabled=True, model_mode=case != 'lane mode')
        self.assertEqual(self.ref.model_recovery, 0.)

  def test_outer_marking_can_only_decay_an_established_model_preference(self):
    self.narrow_two_way_road()
    self.m.laneLineProbs[3] = .20
    self.assertEqual(max(self.tick(12, model_mode=True)), 0.)
    self.m.laneLineProbs[3] = .01
    self.tick(30, model_mode=True)
    last = self.ref.context_stamp
    self.m.laneLineProbs[3] = .20
    shifts = self.tick(4, model_mode=True)
    self.assertTrue(self.ref.outer_line_hold)
    self.assertLessEqual(shifts[0], .04)
    self.assertGreater(shifts[-1], 0.)
    self.assertTrue(np.all(np.diff(shifts) < 0.))
    self.assertEqual(self.ref.width_stamp, last)
    self.assertEqual(self.ref.context_stamp, last)
    for _ in range(5):
      self.assertEqual(self.ref.update(self.m, self.c, 0., self.t, self.t, enabled=True, model_mode=True), shifts[-1])
    self.assertEqual(self.tick(3, model_mode=True)[-1], 0.)
    self.assertFalse(self.ref.supported)

  def test_oscillating_outer_confidence_cannot_extend_hold_or_leak_into_fallback(self):
    # Keep the car 15 cm left of centre in a 2.7 m lane also accepted by the generic guard.
    self.m.laneLines[1].y[:] = -1.20
    self.m.laneLines[2].y[:] = 1.50
    self.m.roadEdges[1].y[:] = 2.00
    guard = ModelNarrowRoadGuard()
    holds = 0
    for prob in [.01]*30 + [.2, .13, .19, .14, .18, .13, .2]:
      self.m.laneLineProbs[3] = prob
      self.t += .05
      before = guard.accel
      guard.single_lane.update(self.m, self.c, 0., self.t, self.t, enabled=True, model_mode=True)
      guard.update(self.m, self.c, 0., 0., self.t, self.t, enabled=True)
      if guard.single_lane.outer_line_hold:
        holds += 1
        self.assertGreater(guard.accel, 0.)
        self.assertLessEqual(guard.accel, before)
    self.assertEqual(holds, 3)
    self.assertFalse(guard.active)
    self.assertFalse(guard.single_lane.supported)

  def test_curve_without_outer_hold_keeps_existing_guard_transition(self):
    self.m.roadEdges[1].y[:] = 2.15
    guard = ModelNarrowRoadGuard()
    k = -.007
    self.c.vEgo = 5.
    for _ in range(50):
      self.t += .05
      guard.update(self.m, self.c, k, k, self.t, self.t, enabled=True)
    self.assertGreater(guard.accel, 0.)
    before = guard.accel
    self.m.laneLineProbs[3] = .16
    self.t += .05
    guard.update(self.m, self.c, k, k, self.t, self.t, enabled=True)
    self.assertIsNone(guard.single_lane.outer_stamp)
    self.assertGreater(guard.accel, 0.)
    self.assertLessEqual(abs(guard.accel-before), .15*.05+1e-9)

  def test_outer_marking_hold_requires_current_corridor(self):
    for case in ('lane mode', 'adjacent', 'outer line', 'weak paint', 'curb', 'white', 'already right',
                 'wide', 'curve', 'blindspot', 'driver', 'blinker'):
      with self.subTest(case=case):
        self.setUp()
        self.narrow_two_way_road()
        self.tick(30, model_mode=True)
        self.m.laneLineProbs[3] = .20
        if case == 'adjacent':
          self.m.meta.laneWidthRight = 1.5
        elif case == 'outer line':
          self.m.laneLineProbs[3] = .25
        elif case == 'weak paint':
          self.m.laneLineProbs[2] = .6
        elif case == 'curb':
          self.m.roadEdges[1].y[5] = 1.2
        elif case == 'white':
          self.c.leftLaneLine = 11
        elif case == 'already right':
          for line in self.m.laneLines + self.m.roadEdges:
            line.y -= .25
        elif case == 'wide':
          self.m.laneLines[2].y += .6
          self.m.roadEdges[1].y += .6
        elif case == 'blindspot':
          self.c.rightBlindspot = True
        elif case == 'driver':
          self.c.steeringPressed = True
        elif case == 'blinker':
          self.c.rightBlinker = True
        self.t += .05
        shift = self.ref.update(self.m, self.c, .005 if case == 'curve' else 0., self.t, self.t,
                                enabled=True, model_mode=case != 'lane mode')
        self.assertEqual(shift, 0.)
        self.assertFalse(self.ref.supported)
        self.assertEqual(self.ref.room, 0.)

  def test_brief_centre_dropout_rechecks_two_distinct_frames_and_current_margin(self):
    self.narrow_two_way_road()
    self.m.laneLines[1].y[:] = -1.16
    self.m.laneLines[2].y[:] = 1.32
    self.m.roadEdges[1].y[:] = 1.82
    self.m.position.y[:] = 0.
    self.tick(30, model_mode=True)
    prior = self.ref.shift
    self.m.laneLineStds[1] = .6
    self.assertEqual(self.tick(2, model_mode=True), [0., 0.])
    self.assertFalse(self.ref.supported)
    self.assertEqual(self.ref.room, 0.)
    self.m.laneLineStds[1] = .22
    self.tick(model_mode=True)
    for _ in range(4):
      self.ref.update(self.m, self.c, 0., self.t, self.t, enabled=True, model_mode=True)
    self.assertEqual(self.ref.model_recovery, 0.)
    self.tick(model_mode=True)
    self.assertGreater(self.ref.model_recovery, self.ref.shift)
    self.assertLessEqual(self.ref.model_recovery, min(prior, self.ref.room))
    self.m.roadEdges[1].y[5] = 1.20
    self.assertEqual(self.tick(model_mode=True), [0.])
    self.assertEqual(self.ref.model_recovery, 0.)
    self.assertEqual(self.ref.resume_shift, 0.)

  def test_long_centre_loss_or_untrusted_edge_clears_preference(self):
    for case in ('long loss', 'edge', 'pinch', 'mode change'):
      with self.subTest(case=case):
        self.setUp()
        self.narrow_two_way_road()
        self.tick(30, model_mode=True)
        self.m.laneLineStds[1] = .6
        self.tick(model_mode=True)
        self.assertGreater(self.ref.resume_shift, 0.)
        if case == 'edge':
          self.m.roadEdgeStds[1] = .8
        elif case == 'pinch':
          self.m.laneLineStds[1] = .22
          self.m.laneLines[2].y[:] = 1.05
        self.assertEqual(max(self.tick(7 if case == 'long loss' else 1, model_mode=case != 'mode change')), 0.)
        self.assertEqual(self.ref.resume_shift, 0.)
        self.assertEqual(self.ref.model_recovery, 0.)

  def test_straight_preference_survives_brief_flicker_without_replaying_steering(self):
    self.narrow_two_way_road()
    self.m.laneLines[1].y[:] = -1.16
    self.m.laneLines[2].y[:] = 1.32
    self.m.roadEdges[1].y[:] = 1.82
    self.m.position.y[:] = 0.
    guard = ModelNarrowRoadGuard()

    def step(k=0., prob=.01):
      self.t += .05
      self.m.laneLineProbs[3] = prob
      return guard.update(self.m, self.c, k, k, self.t, self.t, enabled=True)

    for _ in range(35):
      step()
    previous = guard.bias.shift
    step(-.001, .19)
    self.assertGreater(guard.steady_shift, 0.)
    self.assertLessEqual(guard.steady_shift, previous)
    first = guard.steady_stamp
    step(-.001, .18)
    self.assertEqual(guard.steady_stamp, first)
    # Temporarily lose all paint clearance while the independent edge stays visible.
    self.m.position.y[:] = .17
    self.assertEqual(step(-.001), -.001)
    self.assertEqual(guard.accel, 0.)
    self.m.position.y[:] = 0.
    for _ in range(5):
      before = guard.accel
      command = step(-.001)
      self.assertGreater(command, -.001)
      self.assertLessEqual(command, 0.)
      self.assertLessEqual(guard.accel-before, .15*.05+1e-9)
    self.assertGreater(guard.accel, .015)
    for _ in range(30):
      step()
    self.assertEqual(guard.steady_shift, 0.)
    self.assertIsNone(guard.steady_stamp)

  def test_straight_preference_resets_on_boundary_veto_and_driver_input(self):
    for case in ('boundary', 'driver', 'blindspot', 'stale', 'neighbor'):
      with self.subTest(case=case):
        self.setUp()
        self.narrow_two_way_road()
        guard = ModelNarrowRoadGuard()
        for prob in [.01]*30 + [.2]:
          self.m.laneLineProbs[3] = prob
          self.t += .05
          guard.update(self.m, self.c, 0., 0., self.t, self.t, enabled=True)
        self.assertGreater(guard.steady_shift, 0.)
        self.c.steeringPressed = case == 'driver'
        self.c.rightBlindspot = case == 'blindspot'
        self.m.laneLineProbs[3] = .8 if case == 'neighbor' else .01
        guarded = -.002 if case == 'boundary' else -.001
        self.t += .05
        now = self.t+(.3 if case == 'stale' else 0.)
        self.assertEqual(guard.update(self.m, self.c, -.001, guarded, self.t, now, enabled=True), guarded)
        self.assertEqual(guard.steady_shift, 0.)
        self.assertEqual(guard.accel, 0.)

  def test_returning_model_does_not_stack_full_right_assist_on_a_straight(self):
    self.narrow_two_way_road()
    guard = ModelNarrowRoadGuard()
    for _ in range(30):
      self.t += .05
      guard.update(self.m, self.c, 0., 0., self.t, self.t, enabled=True)
    before = guard.accel
    self.t += .05
    k = .002
    result = guard.update(self.m, self.c, k, k, self.t, self.t, enabled=True)
    self.assertTrue(guard.single_lane.returning_right)
    self.assertLess(guard.accel, before)
    self.assertGreaterEqual(result, k)
    self.assertLessEqual(before-guard.accel, .15*.05+1e-9)
    for line in self.m.laneLines + self.m.roadEdges + [self.m.position]:
      line.y += .002*line.x**2
    self.t += .05
    guard.update(self.m, self.c, k, k, self.t, self.t, enabled=True)
    self.assertFalse(guard.single_lane.returning_right)

  def test_model_mode_keeps_faded_right_line_inside_painted_corridor(self):
    self.m.laneLineProbs[2] = .35
    self.m.laneLineStds[2] = .3
    self.m.roadEdges[1].y[:] = 4.
    self.m.roadEdgeStds[1] = 1.
    self.m.meta.laneWidthRight = 2.
    values = self.tick(60, model_mode=True)
    self.assertGreater(values[-1], 0.)
    self.c.rightLaneLine = 2
    self.assertGreater(self.tick(15, model_mode=True)[-1], 0.)
    self.c.rightBlindspot = True
    self.assertEqual(self.tick(model_mode=True)[-1], 0.)

  def test_opposing_lane_is_not_same_direction_neighbor(self):
    values=self.tick(160)
    self.assertTrue(self.ref.supported)
    self.assertGreater(values[-1],.1)
    self.assertLessEqual(max(values),.25)
    self.assertLessEqual(max(np.diff(values)),.04*.05+1e-10)

  def test_separate_painted_shoulder_allows_more_model_clearance_from_centre_line(self):
    self.m.laneLines[1].y[:] = -1.13
    self.m.laneLines[2].y[:] = 1.34
    self.m.roadEdges[1].y[:] = 1.71
    self.m.laneLineStds[2] = .07
    self.m.roadEdgeStds[1] = .32
    margin = 1.20 + .25*self.m.laneLineStds[2]
    values = self.tick(90, model_mode=True)

    self.assertGreater(values[-1], 1.34 - margin + .06)
    self.assertLessEqual(np.max(np.diff(values)), .055*.05 + 1e-9)
    self.assertGreaterEqual(1.71-.25*.32-values[-1], margin)
    self.assertGreaterEqual(1.34-values[-1], margin-.07)

    # Losing the independent separation restores the original paint margin.
    self.m.roadEdges[1].y[:] = 1.50
    self.assertLessEqual(self.tick(model_mode=True)[-1], 1.34-margin)

    # A newly close physical edge still vetoes all right preference.
    self.m.roadEdges[1].y[:] = 1.20
    self.assertEqual(self.tick(model_mode=True)[-1], 0.)

  def test_extra_shoulder_preference_requires_current_visible_boundaries(self):
    for veto in ('lane mode', 'paint absent', 'edge uncertain', 'neighbor'):
      with self.subTest(veto=veto):
        self.setUp()
        self.m.laneLines[1].y[:] = -1.13
        self.m.laneLines[2].y[:] = 1.34
        self.m.roadEdges[1].y[:] = 1.71
        self.m.laneLineStds[2] = .07
        if veto == 'paint absent':
          self.c.rightLaneLine = 2
        elif veto == 'edge uncertain':
          self.m.roadEdgeStds[1] = .55
        elif veto == 'neighbor':
          self.m.laneLineProbs[3] = .8
        shift = self.tick(90, model_mode=veto != 'lane mode')[-1]
        self.assertLessEqual(shift, 1.34-(1.20+.25*.07) + 1e-9)

  def test_no_yellow_evidence_no_initial_preference(self):
    self.c.leftLaneLine=11
    self.assertEqual(max(self.tick(160)),0.)

  def test_weak_right_line_uses_recent_width_and_edge(self):
    self.tick(50)
    self.m.laneLineProbs[2]=.1;self.m.laneLineStds[2]=.7
    self.assertGreater(self.tick(25)[-1],0.)
    self.assertEqual(self.ref.reason,'single width hold')
    self.assertEqual(self.tick(110)[-1],0.)

  def test_unknown_colour_bridge_expires(self):
    self.tick(50);self.c.leftLaneLine=2
    self.assertGreater(self.tick(10)[-1],0.)
    self.assertEqual(self.tick(40)[-1],0.)

  def test_right_neighbor_or_missing_edge_cancels(self):
    for case in ('neighbor','edge','left','nan'):
      self.setUp();self.tick(50)
      if case=='neighbor':self.m.meta.laneWidthRight=3.;self.m.laneLineProbs[3]=.9
      if case=='edge':self.m.roadEdgeStds[1]=1.
      if case=='left':self.m.laneLineProbs[1]=.1
      if case=='nan':self.m.laneLines[1].y[3]=float('nan')
      self.assertEqual(self.tick()[-1],0.,case)

  def test_close_right_edge_wins_over_preference(self):
    self.tick(60);self.m.roadEdges[1].y[:]=1.2
    self.assertEqual(self.tick()[-1],0.)

  def test_already_right_of_centre_not_pushed(self):
    for line in self.m.laneLines:line.y-=.5
    self.m.roadEdges[1].y-=.5
    self.assertEqual(max(self.tick(120)),0.)

  def test_disabled_stale_driver_and_maneuver_reset(self):
    for case in ('disabled','stale','driver','blinker','blindspot','turn','fast'):
      self.setUp();self.tick(60)
      if case=='driver':self.c.steeringPressed=True
      if case=='blinker':self.c.rightBlinker=True
      if case=='blindspot':self.c.rightBlindspot=True
      if case=='turn':self.m.meta.desire='turnRight'
      if case=='fast':self.c.vEgo=20.
      self.assertEqual(self.ref.update(self.m,self.c,0.,self.t,self.t+(1. if case=='stale' else 0.),enabled=case!='disabled'),0.,case)

  def test_model_mode_acquires_reference_with_untrusted_right_line(self):
    guard=ModelNarrowRoadGuard()
    for _ in range(40):
      self.t+=.05;guard.update(self.m,self.c,0.,0.,self.t,self.t,enabled=True)
    self.m.laneLineProbs[2]=.1;self.m.laneLineStds[2]=.7
    for _ in range(20):
      self.t+=.05;out=guard.update(self.m,self.c,0.,0.,self.t,self.t,enabled=True)
    self.assertGreater(out,0.)
    self.assertEqual(guard.reason,'single width hold')
    self.assertLessEqual(guard.accel,.15)
    self.assertEqual(guard.update(self.m,self.c,0.,-.001,self.t+.05,self.t+.05,enabled=True),-.001)

  def test_stopping_model_path_still_uses_the_verified_near_corridor(self):
    self.c.vEgo = 4.
    self.m.position.x = np.r_[np.linspace(0., 8.7, 24), np.linspace(8.7, 8.4, 9)]
    self.m.position.y = np.zeros(33)
    guard = ModelNarrowRoadGuard()
    for _ in range(50):
      self.t += .05
      out = guard.update(self.m, self.c, 0., 0., self.t, self.t, enabled=True)
    self.assertEqual(guard.reason, 'single tracking')
    self.assertGreater(out, 0.)
    self.assertLessEqual(guard.accel, .15)

    # The same prediction must yield when the measured edge uses the margin.
    self.m.roadEdges[1].y[:] = 1.2
    self.t += .05
    self.assertEqual(guard.update(self.m, self.c, 0., 0., self.t, self.t, enabled=True), 0.)

  def test_stopping_model_path_requires_a_monotonic_prefix_and_full_coverage(self):
    self.c.vEgo = 4.
    self.m.position.y = np.zeros(33)
    for case in ('reversal before horizon', 'stops before horizon'):
      with self.subTest(case=case):
        self.ref = SingleLaneReference()
        if case == 'reversal before horizon':
          self.m.position.x = np.linspace(0., 8.7, 33)
          self.m.position.x[8] = self.m.position.x[7]-.1
        else:
          self.m.position.x = np.linspace(0., 5.9, 33)
        self.assertEqual(max(self.tick(50, model_mode=True)), 0.)
        self.assertFalse(self.ref.supported)

  def test_moderate_painted_right_line_maintains_confirmed_width(self):
    self.tick(40)
    self.m.laneLineProbs[2]=.28;self.m.laneLineStds[2]=.37
    self.assertGreater(self.tick(140)[-1],0.)
    self.assertTrue(self.ref.supported)
    self.m.laneLines[2].y += .3
    self.tick(110)
    self.assertFalse(self.ref.supported)

  def test_calibrated_path_does_not_stack_right_bias_or_cross_margin(self):
    self.tick(160)
    path=np.column_stack((self.m.position.x,self.m.position.y.copy()))
    self.assertGreater(self.ref.for_path(path),0.)
    path[:,1]=.6
    self.assertEqual(self.ref.for_path(path),0.)
    path[:,1]=self.ref.shift*.5
    self.assertLess(self.ref.for_path(path),self.ref.shift)

  def test_lane_to_model_transition_retains_observed_width(self):
    guard=ModelNarrowRoadGuard()
    for _ in range(40):
      self.t+=.05
      guard.single_lane.update(self.m,self.c,0.,self.t,self.t,enabled=True)
      guard.reset(reset_reference=False)
    self.m.laneLineProbs[2]=.1;self.m.laneLineStds[2]=.7
    self.t+=.05
    out=guard.update(self.m,self.c,0.,0.,self.t,self.t,enabled=True)
    self.assertGreater(out,0.)
    self.assertEqual(guard.reason,'single width hold')

  def test_brief_left_uncertainty_uses_recent_strong_reference_only(self):
    self.tick(40)
    self.m.laneLineProbs[1]=.7;self.m.laneLineStds[1]=.38
    self.assertGreater(self.tick(10)[-1],0.)
    self.assertEqual(self.tick(15)[-1],0.)
    self.ref=SingleLaneReference()
    self.assertEqual(max(self.tick(30)),0.)

  def test_duplicate_frame_does_not_increase_shift(self):
    self.tick(60);old=self.ref.shift
    for _ in range(100):self.ref.update(self.m,self.c,0.,self.t,self.t,enabled=True)
    self.assertEqual(old,self.ref.shift)


if __name__=='__main__':unittest.main()
