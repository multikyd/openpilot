import copy
import math
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np

from openpilot.selfdrive.controls.lib.model_lane_guard import LaneCurveExitGuard, ModelLaneGuard, LanePositionGuard, model_right_curve_exit


def fixture(side=1, offset=.65):
  speed, curvature = 17., side*.008
  x = np.linspace(0., 100., 33)
  center = .5*curvature*x*x-side*offset
  lines = [NS(x=x, y=center+v) for v in (-5.25, -1.75, 1.75, 5.25)]
  model = NS(laneLines=lines, laneLineProbs=[.8, .95, .95, .8], laneLineStds=[.1]*4,
             position=NS(x=x, y=.5*curvature*x*x), meta=NS(laneChangeState='off', desire='none'))
  cs = NS(vEgo=speed, steeringPressed=False, leftBlinker=False, rightBlinker=False)
  return model, cs, curvature


class TestLaneCurveExitGuard(unittest.TestCase):
  def setup_bend(self, side=1):
    self.model, self.cs, k = fixture(side, offset=.55)
    self.model.action = NS(desiredCurvature=.45*k)
    self.plan = NS(mpcSolutionValid=True, curvatures=np.linspace(k, .5*k, 9), dPathPoints=[-.3*side])
    self.guard = LaneCurveExitGuard()

  def sample(self, stamp, fresh=True):
    return self.guard.limit(self.model, self.plan, self.cs, stamp, fresh=fresh, camera_offset=0.)

  def test_sustained_bend_needs_measured_and_predicted_inside_error(self):
    for side in (1, -1):
      self.setup_bend(side)
      self.cs.leftBlindspot = self.cs.rightBlindspot = False
      x = np.linspace(0., 40., 33)
      y = side*.0014*x*x
      self.model.position = NS(x=x, y=y)
      self.model.laneLines = [NS(x=x, y=y+delta-side*.28) for delta in (-4.,-1.4,1.4,4.)]
      self.model.action.desiredCurvature = side*.0025
      self.plan = NS(mpcSolutionValid=True, useLaneLines=True, lProb=.95, rProb=.95,
                     curvatures=side*np.linspace(.002, .0028, 9), dPathPoints=y-side*.32, position=NS(x=x,y=y))
      for _ in range(10):
        self.assertIsNone(self.sample(0.))
      for i in range(1, 15):
        limit = self.sample(i*.05)
      self.assertEqual(limit, (side, .002, 1., .10))
      for obj, attr, value in ((self.cs,'leftBlindspot',True), (self.cs,'steeringPressed',True),
                               (self.plan,'useLaneLines',False), (self.plan,'rProb',.5),
                               (self.plan,'position',NS(x=x,y=y-side*.28)), (self.plan,'dPathPoints',y)):
        with patch.object(obj, attr, value):
          for i in range(20):
            self.assertIsNone(self.sample(1.+i*.05))

  def test_early_tracking_needs_strong_middle_lane_evidence(self):
    self.setup_bend()
    self.cs.leftBlindspot = self.cs.rightBlindspot = False
    x = np.linspace(0., 40., 33)
    y = .0014*x*x
    self.model.position = NS(x=x, y=y)
    self.model.laneLines = [NS(x=x, y=y+delta-.09) for delta in (-4.,-1.35,1.35,4.)]
    self.model.action.desiredCurvature = .0025
    self.plan = NS(mpcSolutionValid=True, useLaneLines=True, lProb=.95, rProb=.95,
                   curvatures=np.linspace(.002, .0028, 9), dPathPoints=y-.15, position=NS(x=x,y=y))
    self.model.meta.laneWidthLeft = 3.
    for i in range(12):
      self.assertIsNone(self.sample(.05*i))
    self.model.meta.laneWidthRight = 3.
    for i in range(12, 15):
      self.assertIsNone(self.sample(.05*i))
    for i in range(15, 27):
      limit = self.sample(.05*i)
    self.assertTrue(0. < limit[2] < .25)
    self.model.laneLineProbs[2] = .85
    self.assertIsNone(self.sample(1.4))

  def test_mirrored_exit_requires_distinct_frames_and_agreeing_previews(self):
    for side in (-1, 1):
      self.setup_bend(side)
      for _ in range(50):
        self.assertIsNone(self.sample(0.))
      for i in range(1, 8):
        result = self.sample(i*.05)
      self.assertEqual(result, (side, .004, 1.))
      self.model.action.desiredCurvature = side*.009
      self.assertIsNone(self.sample(.4))
      self.model.action.desiredCurvature = side*.003
      self.plan.curvatures[8] = side*.009
      for i in range(9, 18):
        self.assertIsNone(self.sample(i*.05))

  def setup_opening_bend(self, side=1):
    self.setup_bend(side)
    x = np.linspace(0., 60., 33)
    center = side*(.0038*x*x-.00023*x*x*x/6.-.07)
    self.model.laneLines = [NS(x=x, y=center+shift) for shift in (-4.35,-1.45,1.45,4.35)]
    self.plan.dPathPoints = [-.12*side]
    return center, x

  def test_geometry_can_unwind_near_center_after_a_bend_in_either_direction(self):
    for side in (-1, 1):
      self.setup_opening_bend(side)
      for _ in range(30):
        self.assertIsNone(self.sample(0.))
      for i in range(1, 7):
        result = self.sample(.05*i)
      self.assertIsNotNone(result)
      self.assertEqual(result[0], side)
      self.assertGreater(result[1], .005)
      self.assertLess(result[1], .008)
      self.assertGreater(result[2], .5)

  def test_opening_geometry_does_not_ease_a_tightening_bend_or_outside_car(self):
    for kind in ('tightening', 'outside', 'weak paint', 'too narrow', 'straight'):
      with self.subTest(kind=kind):
        center, x = self.setup_opening_bend()
        if kind == 'tightening':
          center = .002*x*x+.00025*x*x*x/6.-.07
          self.model.laneLines = [NS(x=x, y=center+shift) for shift in (-4.35,-1.45,1.45,4.35)]
        elif kind == 'outside':
          for line in self.model.laneLines:
            line.y += .2
        elif kind == 'weak paint':
          self.model.laneLineProbs[1] = .35
        elif kind == 'too narrow':
          self.model.laneLines[1].y += .5
        else:
          self.plan.curvatures *= 0.
          self.model.action.desiredCurvature = 0.
        for i in range(12):
          self.assertIsNone(self.sample(.05*i))

  def test_opening_geometry_fades_on_paint_loss_and_resets_on_override(self):
    self.setup_opening_bend()
    for i in range(10):
      before = self.sample(.05*i)
    self.assertIsNotNone(before)
    self.model.laneLineProbs[1] = .25
    after = self.sample(.65)
    self.assertIsNotNone(after)
    self.assertGreaterEqual(after[1], before[1])
    self.assertLess(after[2], before[2])
    self.assertIsNone(self.sample(.75))
    self.model.laneLineProbs[1] = .95
    for i in range(16, 23):
      self.sample(.05*i)
    self.cs.steeringPressed = True
    self.assertIsNone(self.sample(1.15))
    self.assertIsNone(self.guard.geometry_seen)

  def test_weak_paint_can_only_continue_a_confirmed_exit_briefly(self):
    self.setup_bend()
    self.model.laneLineProbs[2] = .25
    for i in range(10):
      self.assertIsNone(self.sample(i*.05))
    self.model.laneLineProbs[2] = .9
    for i in range(10, 18):
      self.sample(i*.05)
    self.model.laneLineProbs[2] = .2
    self.assertTrue(0. < self.sample(1.35)[2] < 1.)
    self.assertIsNone(self.sample(1.55))

  def test_override_stale_or_centered_resets_confirmation(self):
    for change in ('steeringPressed', 'rightBlinker', 'leftBlinker', 'stale', 'centered', 'laneChange', 'invalid'):
      self.setup_bend()
      for i in range(8):
        result = self.sample(i*.05)
      self.assertIsNotNone(result)
      if change == 'centered':
        self.model.laneLines = fixture(offset=0.)[0].laneLines
      elif change == 'laneChange':
        self.model.meta.laneChangeState = 'laneChangeStarting'
      elif change == 'invalid':
        self.plan.curvatures[8] = math.nan
      elif change != 'stale':
        setattr(self.cs, change, True)
      self.assertIsNone(self.sample(.4, fresh=change != 'stale'))
      self.assertIsNone(self.guard.last_seen)


class TestModelRightCurveExit(unittest.TestCase):
  def setUp(self):
    self.model, self.cs, _ = fixture()
    x = np.linspace(0., 25., 33)
    y = .0017*x*x
    self.model.position = NS(x=x, y=y)
    self.model.roadEdges = [None, NS(x=x, y=y + 1.56 - .009*x)]
    self.model.roadEdgeStds = [.95, .49]
    self.model.action = NS(desiredCurvature=.00327)
    self.cs.rightLaneLine, self.cs.vEgo = 21, 26.8/3.6

  def test_recognizes_closing_edge_when_model_releases_turn(self):
    self.assertTrue(model_right_curve_exit(self.model, self.cs, .00327, .0041, .04, fresh=True))
    self.assertFalse(model_right_curve_exit(self.model, self.cs, .00327, .0029, .04, fresh=True))
    self.assertFalse(model_right_curve_exit(self.model, self.cs, .00327, .0041, .04, fresh=False))
    # Preserve the existing filters during larger independent boundary corrections.
    self.assertFalse(model_right_curve_exit(self.model, self.cs, .0028, .0041, .04, fresh=True))

  def test_parallel_uncertain_or_blocked_edge_does_not_change_filter(self):
    for case in ('parallel', 'low_confidence', 'high_speed', 'steering', 'blinker', 'left_turn', 'unpainted'):
      with self.subTest(case=case):
        self.setUp()
        if case == 'parallel':
          self.model.roadEdges[1].y = self.model.position.y + 1.45
        elif case == 'low_confidence':
          self.model.roadEdgeStds[1] = .70
        elif case == 'high_speed':
          self.cs.vEgo = 22.
        elif case == 'steering':
          self.cs.steeringPressed = True
        elif case == 'blinker':
          self.cs.leftBlinker = True
        elif case == 'left_turn':
          self.model.action.desiredCurvature *= -1.
        elif case == 'unpainted':
          self.cs.rightLaneLine = 2
        self.assertFalse(model_right_curve_exit(self.model, self.cs, .00327, .0041, .04, fresh=True))


class TestModelLaneGuard(unittest.TestCase):
  def settle(self, guard, model, cs, curvature, steps=30, start=100., **kwargs):
    result = []
    for i in range(steps):
      stamp = start+i*.05
      result.append(guard.update(model, cs, curvature, stamp, stamp+.02, camera_offset=0., **kwargs))
    return result

  def test_mirrored_curves_correct_only_outward(self):
    outputs = []
    for side in (-1, 1):
      model, cs, k = fixture(side);g=ModelLaneGuard()
      values=self.settle(g, model, cs, k)
      self.assertLess(abs(values[-1]), abs(k))
      self.assertTrue(all(.75*abs(k)-1e-12 <= abs(v) <= abs(k)+1e-12 and v*k>0 for v in values))
      self.assertLessEqual(abs(g.accel), .45)
      outputs.append(values[-1])
    self.assertAlmostEqual(outputs[0], -outputs[1])

  def test_centered_curve_remains_model_command(self):
    for side in (-1, 1):
      model, cs, k=fixture(side, offset=0.)
      self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))

  def test_outside_offset_does_not_reduce_needed_turn(self):
    model,cs,k=fixture(offset=-.8)
    self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))

  def test_model_prediction_close_to_boundary_can_trigger_before_current_offset(self):
    model,cs,k=fixture(offset=.1)
    model.position.y += .002*model.position.x**2
    g=ModelLaneGuard();self.settle(g,model,cs,k)
    self.assertLess(g.accel,0)

  def test_unique_frames_required_for_confirmation(self):
    model,cs,k=fixture();g=ModelLaneGuard()
    for i in range(15):
      self.assertEqual(g.update(model,cs,k,100.,100.+i*.01,camera_offset=0),k)
    self.assertLess(g.evidence,.2)
    self.assertEqual(g.accel,0)

  def test_correction_jerk_bound_on_valid_frames(self):
    model,cs,k=fixture();g=ModelLaneGuard();values=self.settle(g,model,cs,k)
    accel=(np.array([k]+values)-k)*cs.vEgo**2
    self.assertLessEqual(max(abs(np.diff(accel))),.05+1e-12)

  def test_missing_or_stale_data_removes_correction(self):
    for age in (.26, -.02):
      model,cs,k=fixture();g=ModelLaneGuard();self.settle(g,model,cs,k)
      self.assertEqual(g.update(model,cs,k,102.,102.+age),k)
      self.assertEqual(g.accel,0)

  def test_driver_input_blinkers_and_disabled_remove_correction(self):
    for flag in ('steeringPressed','leftBlinker','rightBlinker'):
      model,cs,k=fixture();g=ModelLaneGuard();self.settle(g,model,cs,k);setattr(cs,flag,True)
      self.assertEqual(g.update(model,cs,k,102.,102.02),k)
      self.assertEqual(g.accel,0)
    model,cs,k=fixture();g=ModelLaneGuard();self.settle(g,model,cs,k)
    self.assertEqual(g.update(model,cs,k,102.,102.02,enabled=False),k)

  def test_lane_change_and_turn_desire_bypass(self):
    for field,value in [('laneChangeState','laneChangeStarting'),('desire','laneChangeLeft'),('desire','turnRight')]:
      model,cs,k=fixture();setattr(model.meta,field,value)
      self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))

  def test_weak_inside_line_bypasses_but_weak_outside_line_does_not(self):
    model,cs,k=fixture();model.laneLineProbs[2]=.5
    self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))
    model,cs,k=fixture();model.laneLineStds[2]=.31
    self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))
    model,cs,k=fixture();model.laneLineStds[1]=1.;model.laneLineProbs[1]=.1
    self.assertLess(self.settle(ModelLaneGuard(),model,cs,k)[-1],k)

  def test_confidence_reduces_correction(self):
    model,cs,k=fixture();a=self.settle(ModelLaneGuard(),model,cs,k)[-1]
    model.laneLineStds[2]=.25;b=self.settle(ModelLaneGuard(),model,cs,k)[-1]
    self.assertLess(abs(b-k),abs(a-k))

  def test_invalid_corridors_and_paths_bypass(self):
    for case in ('narrow','wide','diverging','crossed','nan','short','duplicate_x','behind'):
      model,cs,k=fixture()
      if case=='narrow':model.laneLines[2].y=model.laneLines[1].y+2.5
      elif case=='wide':model.laneLines[2].y=model.laneLines[1].y+5.
      elif case=='diverging':model.laneLines[2].y+=.08*model.position.x
      elif case=='crossed':model.laneLines[2].y=model.laneLines[1].y-1.
      elif case=='nan':model.laneLines[2].y[3]=math.nan
      elif case=='short':model.position.x=model.position.x[:5];model.position.y=model.position.y[:5]
      elif case=='duplicate_x':model.position.x[1]=model.position.x[0]
      elif case=='behind':model.position.x=model.position.x+2
      self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)),case)

  def test_s_curve_does_not_carry_old_boundary_correction(self):
    model,cs,k=fixture();g=ModelLaneGuard();self.settle(g,model,cs,k)
    self.assertLess(g.accel,0)
    model2,cs2,k2=fixture(-1)
    result=g.update(model2,cs2,k2,101.5,101.52,camera_offset=0.)
    self.assertEqual(result,k2)
    self.assertEqual(g.accel,0)
    self.assertGreater(self.settle(g,model2,cs2,k2,start=101.55)[-1],k2)

  def test_straight_exit_resets_boundary_state(self):
    model,cs,k=fixture();g=ModelLaneGuard();self.settle(g,model,cs,k)
    self.assertEqual(g.update(model,cs,.0005,102.,102.02),.0005)
    self.assertEqual(g.accel,0)

  def test_boundary_identity_jump_requires_new_evidence(self):
    model,cs,k=fixture();g=ModelLaneGuard();self.settle(g,model,cs,k)
    for line in model.laneLines:line.y-=.6
    self.assertEqual(g.update(model,cs,k,101.5,101.52,camera_offset=0),k)
    self.assertEqual(g.accel,0)

  def test_speed_range_and_nonfinite_scalars(self):
    for speed in (0.,7.,36.,math.nan):
      model,cs,k=fixture();cs.vEgo=speed
      self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))
    model,cs,k=fixture()
    self.assertEqual(ModelLaneGuard().update(model,cs,k,100.,100.02,camera_offset=math.nan),k)

  def test_speed_change_does_not_exceed_fractional_curvature_bound(self):
    model,cs,k=fixture();g=ModelLaneGuard();self.settle(g,model,cs,k)
    cs.vEgo=8.
    result=g.update(model,cs,.0013,101.45,101.49,camera_offset=0.)
    self.assertGreaterEqual(result,.0013*.75-1e-12)

  def test_invalid_frame_gap_restarts_confirmation(self):
    model,cs,k=fixture();g=ModelLaneGuard();self.settle(g,model,cs,k)
    self.assertEqual(g.update(model,cs,k,105.,105.02,camera_offset=0),k)
    self.assertEqual(g.accel,0)


  def test_anticipates_before_old_margin_is_reached(self):
    model,cs,k=fixture(offset=.35)  # 1.40m margin: outside the old 1.32m trigger.
    g=ModelLaneGuard();values=self.settle(g,model,cs,k)
    self.assertLess(values[-1],k)
    self.assertGreater(g.penetration,0.)

  def test_far_ramp_fold_does_not_disable_local_prediction(self):
    model,cs,k=fixture()
    model.position.x[-3:]=[90.,88.,85.]
    g=ModelLaneGuard();self.settle(g,model,cs,k)
    self.assertLess(g.accel,0.)

  def test_short_local_coverage_does_not_start_correction(self):
    model,cs,k=fixture();model.position.x=np.linspace(0.,5.,33)
    self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))

  def test_prediction_noise_beyond_local_horizon_is_ignored(self):
    model,cs,k=fixture();model.position.y[-1]=math.nan
    self.assertLess(self.settle(ModelLaneGuard(),model,cs,k)[-1],k)

  def test_weak_line_releases_gradually_without_adding_correction(self):
    model,cs,k=fixture();g=ModelLaneGuard();self.settle(g,model,cs,k)
    previous=g.accel
    model.laneLineProbs[2]=.4
    result=g.update(model,cs,k,101.5,101.52,camera_offset=0.)
    self.assertGreater(result,k+previous/cs.vEgo**2)
    self.assertLess(result,k)
    self.assertLessEqual(abs(g.accel-previous),.30*.05+1e-12)
    values=self.settle(g,model,cs,k,steps=160,start=101.55)
    self.assertAlmostEqual(values[-1],k,places=7)

  def test_observation_noise_has_bounded_slow_correction(self):
    model,cs,k=fixture(offset=.4);g=ModelLaneGuard();values=[0.]
    for i in range(120):
      model.laneLineProbs[2]=.64 if i%2 else .95
      stamp=100+i*.05
      g.update(model,cs,k,stamp,stamp+.02,camera_offset=0.)
      values.append(g.accel)
    self.assertLess(values[-1],0.)
    self.assertLessEqual(max(abs(np.diff(values))),.40*.05+1e-12)
    self.assertTrue(all(a<=0 for a in values))

  def test_smoothed_release_when_width_temporarily_uncertain(self):
    model,cs,k=fixture();g=ModelLaneGuard();self.settle(g,model,cs,k)
    previous=g.accel
    model.laneLines[1].y-=1.2  # Width unreliable, inside line identity unchanged.
    result=g.update(model,cs,k,101.5,101.52,camera_offset=0.)
    self.assertLess(result,k)
    self.assertLessEqual(abs(g.accel-previous),.30*.05+1e-12)

  def test_centered_narrow_corridor_does_not_get_preference_bias(self):
    model,cs,k=fixture(offset=0.)
    center=model.position.y
    model.laneLines[1].y=center-1.425;model.laneLines[2].y=center+1.425
    self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))

  def test_gentle_curve_keeps_original_margin(self):
    model,cs,k=fixture(offset=.30)
    k=.0025
    self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))

  def test_recent_painted_boundary_supports_a_narrow_corridor_in_both_directions(self):
    for side in (-1, 1):
      model,cs,k=fixture(side,offset=.4)
      center=model.position.y-side*.4
      model.laneLines[1].y=center-1.275;model.laneLines[2].y=center+1.275
      setattr(cs,'rightLaneLine' if side>0 else 'leftLaneLine',11)
      g=ModelLaneGuard();values=self.settle(g,model,cs,k)
      self.assertLess(abs(values[-1]),abs(k))
      model.laneLineProbs[2 if side>0 else 1]=.48
      self.settle(g,model,cs,k,start=101.55,steps=8)
      self.assertGreater(g.confidence,0.)
      self.assertGreater(g.evidence,0.)
      self.assertLess(g.accel*side,0.)

  def test_recent_painted_boundary_can_bridge_moderate_std_increase(self):
    model,cs,k=fixture();cs.rightLaneLine=11;g=ModelLaneGuard()
    self.settle(g,model,cs,k)
    model.laneLineProbs[2]=.6;model.laneLineStds[2]=.42
    values=self.settle(g,model,cs,k,start=101.5,steps=10)
    self.assertGreater(g.evidence,0.)
    self.assertLess(values[-1],k)
    fresh=ModelLaneGuard()
    self.assertTrue(all(v==k for v in self.settle(fresh,model,cs,k,steps=10)))

  def test_weak_painted_line_cannot_acquire_without_recent_reliable_geometry(self):
    model,cs,k=fixture();cs.rightLaneLine=11;model.laneLineProbs[2]=.48
    self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))

  def test_painted_line_memory_expires_without_reliable_observations(self):
    model,cs,k=fixture();cs.rightLaneLine=11;g=ModelLaneGuard();self.settle(g,model,cs,k)
    model.laneLineProbs[2]=.48
    self.settle(g,model,cs,k,start=101.5,steps=30)
    self.assertEqual(g.confidence,0.)
    self.assertEqual(g.evidence,0.)

  def test_centered_narrow_painted_corridor_keeps_original_turn(self):
    model,cs,k=fixture(offset=0.);cs.rightLaneLine=11
    model.laneLines[1].y=model.position.y-1.275;model.laneLines[2].y=model.position.y+1.275
    self.assertTrue(all(v==k for v in self.settle(ModelLaneGuard(),model,cs,k)))


class TestLanePositionGuard(unittest.TestCase):
  def setUp(self):
    self.md,self.cs,self.k=fixture(offset=.35)
    self.md.meta.laneWidthLeft=1.
    self.md.meta.laneWidthRight=3.2
    self.md.laneLineProbs[0]=.05
    self.h=LanePositionGuard()
    self.t=10.

  def tick(self,count=1,**kw):
    out=[]
    for _ in range(count):
      self.t+=.05
      args=dict(model=self.md,cs=self.cs,curvature=self.k,guarded=self.k,
                stamp=self.t,now=self.t,preference=-.07,camera_offset=0.,actuator_delay=.4,enabled=True)
      args.update(kw)
      out.append(self.h.update(**args))
    return out

  def test_recovers_left_in_both_turn_directions_with_bounded_command(self):
    for k in (.008,-.008):
      self.setUp();self.k=k
      outputs=self.tick(70)
      self.assertLess(outputs[-1],k)
      self.assertLessEqual(abs((outputs[-1]-k)*self.cs.vEgo**2),.300001)
      self.assertTrue(all(v*k>0 for v in outputs))
      self.assertLessEqual(max(abs(b-a)*self.cs.vEgo**2 for a,b in zip(outputs,outputs[1:])),.35*.05+1e-8)

  def test_extended_lane_mode_range_retains_model_mode_cap(self):
    normal = self.tick(50, preference=-.10)
    self.assertLess(normal[-1], self.k)
    self.setUp()
    self.assertEqual(self.tick(50, preference=-.30), normal)

  def test_centered_car_at_left_preference_needs_no_extra_command(self):
    self.setUp()
    for line,offset in zip(self.md.laneLines,(-5.25,-1.75,1.75,5.25)):
      line.y=self.md.position.y+offset+.07
    self.assertTrue(all(v==self.k for v in self.tick(70)))

  def test_middle_curve_uses_center_while_straight_keeps_left_preference(self):
    self.md.meta.laneWidthLeft = self.md.meta.laneWidthRight = 3.2
    self.md.laneLineProbs[0] = self.md.laneLineProbs[3] = .8
    self.md.position.y[:] = 0.
    for line, offset in zip(self.md.laneLines, (-5.25, -1.75, 1.75, 5.25), strict=True):
      line.y[:] = offset
    self.k = -.006
    self.assertEqual(self.tick(60)[-1], self.k)
    self.k = 0.
    self.assertLess(self.tick(60)[-1], self.k)

  def test_small_early_straight_recovery_requires_confirmed_middle_geometry(self):
    for case in ('safe', 'weak paint', 'curve', 'near left boundary'):
      with self.subTest(case=case):
        self.setUp()
        self.k = .0008 if case != 'curve' else .004
        self.md.meta.laneWidthLeft = self.md.meta.laneWidthRight = 3.2
        self.md.laneLineProbs[0] = self.md.laneLineProbs[3] = .8
        self.md.position.y[:] = 0.
        center = -.45 if case == 'near left boundary' else -.30
        for line, y in zip(self.md.laneLines, (-5.25, -1.75, 1.75, 5.25), strict=True):
          line.y[:] = y+center
        if case == 'weak paint':
          self.md.laneLineProbs[2] = .75
        if case == 'near left boundary':
          self.md.position.y[:] = -np.clip(self.md.position.x/12., 0., 1.)
        values = self.tick(6)
        self.assertEqual(values[:3], [self.k]*3)
        if case == 'safe':
          self.assertLess(values[-1], self.k)
          self.assertLessEqual((self.k-min(values))*self.cs.vEgo**2, .08)
        else:
          self.assertEqual(values[-1], self.k)

  def test_physical_left_edge_can_confirm_leftmost_without_trusting_width_alone(self):
    self.md.meta.laneWidthLeft = 2.0
    self.k = .001
    self.md.roadEdges = [NS(x=self.md.position.x, y=self.md.laneLines[1].y-.2), None]
    self.md.roadEdgeStds = [.75, .95]
    self.assertEqual(self.tick(35), [self.k]*35)
    self.md.roadEdgeStds[0] = .2
    self.assertLess(self.tick(35)[-1], self.k)
    self.cs.leftBlindspot = True
    self.assertEqual(self.tick(), [self.k])
    self.cs.leftBlindspot = False
    self.assertLess(self.tick(35)[-1], self.k)
    self.md.roadEdges[0].y = self.md.laneLines[1].y+.1
    self.md.position.y = self.md.laneLines[1].y+1.35
    self.assertEqual(self.tick(), [self.k])

  def test_reliable_left_can_continue_when_other_boundary_weakens(self):
    self.tick(35);self.md.laneLineProbs[2]=.25;self.md.laneLineStds[2]=.5
    self.assertLess(self.tick(20)[-1],self.k)

  def test_right_reference_needs_recent_confirmed_lane_width(self):
    self.md.laneLineProbs[1]=.2
    self.assertTrue(all(v==self.k for v in self.tick(40)))
    self.setUp();self.tick(30);self.md.laneLineProbs[1]=.2
    self.assertLess(self.tick(15)[-1],self.k)
    self.tick(180)
    self.assertAlmostEqual(self.h.accel,0.,places=5)

  def test_weak_data_cannot_build_and_extended_loss_releases(self):
    self.tick(25);before=self.h.accel
    self.md.laneLineProbs[1]=self.md.laneLineProbs[2]=.2
    self.tick(5)
    self.assertGreaterEqual(self.h.accel,before-1e-9)
    self.tick(160)
    self.assertAlmostEqual(self.h.accel,0.,places=6)

  def test_blinkers_driver_override_stale_model_and_disable_clear(self):
    for key in ('leftBlinker','rightBlinker','steeringPressed'):
      self.setUp();self.tick(30);setattr(self.cs,key,True)
      self.assertEqual(self.tick(),[self.k])
    self.setUp();self.tick(30)
    self.assertEqual(self.tick(now=self.t+1.),[self.k])
    self.setUp();self.tick(30);self.assertEqual(self.tick(enabled=False),[self.k])

  def test_clear_rightmost_context_retains_existing_profile(self):
    self.tick(30)
    self.md.meta.laneWidthRight=.8;self.md.meta.laneWidthLeft=3.2
    self.md.laneLineProbs[0]=.8;self.md.laneLineProbs[3]=.05
    self.assertEqual(self.tick(),[self.k])

  def test_single_lane_with_yellow_centerline_retains_opposing_traffic_margin(self):
    self.tick(30)
    self.md.meta.laneWidthLeft=.7;self.md.meta.laneWidthRight=.7
    self.md.laneLineProbs[0]=self.md.laneLineProbs[3]=.05
    self.cs.leftLaneLine=21
    self.assertEqual(self.tick(),[self.k])

  def test_zero_preference_and_lane_change_are_disabled(self):
    self.assertEqual(self.tick(30,preference=0.),[self.k]*30)
    self.md.meta.laneChangeState='laneChangeStarting'
    self.assertEqual(self.tick(30),[self.k]*30)

  def test_existing_boundary_correction_is_not_added_twice(self):
    self.tick(70)
    stronger=self.k-.0015
    self.assertEqual(self.tick(guarded=stronger)[0],stronger)
    protect_left=self.k+.001
    self.assertEqual(self.tick(guarded=protect_left)[0],protect_left)

  def test_duplicate_model_timestamp_cannot_integrate_again(self):
    self.tick(35);before=self.h.accel
    for _ in range(100):
      self.h.update(self.md,self.cs,self.k,self.k,self.t,self.t,
                    preference=-.07,camera_offset=0.)
    self.assertEqual(self.h.accel,before)

  def test_bad_geometry_and_missing_preference_cannot_keep_command(self):
    self.tick(30);self.md.laneLines[1].y[0]=math.nan
    self.assertEqual(self.tick(),[self.k])
    self.assertEqual(self.h.accel,0.)
    self.setUp();self.assertEqual(self.tick(preference=None),[self.k])

  def test_lane_filter_retains_planner_target_without_extra_adjustment(self):
    import ast
    from pathlib import Path
    tree=ast.parse((Path(__file__).parents[1]/'controlsd.py').read_text(encoding='utf8'))
    f=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='lane_curve_command')
    env=dict(np=np,DT_CTRL=.01,get_lag_adjusted_curvature=lambda *args:.008)
    exec(compile(ast.Module(body=[f],type_ignores=[]),'actual_lane_command','exec'),env)
    fn=env['lane_curve_command'];previous=.008
    for _ in range(500):
      previous,_=fn(None,17.,[],[],[],.4,.1,previous,False)
    self.assertAlmostEqual(previous,.008,places=8)
    for side in (-1, 1):
      env['get_lag_adjusted_curvature'] = lambda *args: side*.008
      for direction, expected in ((side, .008-.65/17.**2), (-side, .008)):
        value, _ = fn(None,17.,[],[],[],.4,0.,0.,False,exit_limit=(direction, .004, 1.))
        self.assertAlmostEqual(value, side*expected)
      value, _ = fn(None,17.,[],[],[],.4,0.,0.,False,exit_limit=(side, .0079, 1.))
      self.assertAlmostEqual(value, side*.0079)


class TestPositionGuardRouting(unittest.TestCase):
  """Execute the actual control-selection block without device bindings."""
  def setUp(self):
    import ast
    from pathlib import Path
    tree=ast.parse((Path(__file__).parents[1]/'controlsd.py').read_text(encoding='utf8'))
    controls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Controls')
    method=next(n for n in controls.body if isinstance(n,ast.FunctionDef) and n.name=='state_control')
    helper=next(n for n in method.body if isinstance(n,ast.FunctionDef) and n.name=='position_curvature')
    start=method.body.index(helper)
    block=method.body[start:start+6]  # helper, lane observation, controller selection, guard resets
    self.code=compile(ast.Module(body=block,type_ignores=[]),'actual_control_selection','exec')
    self.position=NS(update=Mock(return_value=.003),reset=Mock())
    self.boundary=NS(update=Mock(return_value=.004),reset=Mock())
    self.narrow=NS(update=Mock(side_effect=lambda model,cs,curvature,guarded,*args,**kw:guarded),
                   reset=Mock(),active=False,single_lane=NS(update=Mock(),supported=False))
    sm={'lateralManeuverPlan':NS(desiredCurvature=.006),'kisaNavigation':NS(naviHighway=False)}
    sm['radarState'] = NS(leadOne=NS(present=True, dRel=4., vLead=0.))
    class Messages(dict):
      valid={'lateralManeuverPlan':False}
      logMonoTime=dict.fromkeys(('modelV2','carState','radarState','longitudinalPlan'),10_000_000_000)
      def all_checks(self, services):
        return True
    self.approach = NS(update=Mock(side_effect=lambda value,*args,**kwargs:value), reset=Mock())
    self.controls=NS(LaC=NS(),stop_approach_guard=self.approach,lane_position_guard=self.position,model_lane_guard=self.boundary,
                    model_narrow_road_guard=self.narrow,
                    sm=Messages(sm),lanefull_mode_enabled=True,e2e_lat=False,curvature=.001,
                    CP=NS(brand="hyundai"),lat_smooth_seconds=.1,desired_curvature=.002,
                    lane_center_preference=-.03,camera_offset=.04,narrow_guard_used=False)
    self.env=dict(self=self.controls,exit_limit=None,fresh=True,CC=NS(latActive=True,longActive=True),
                  LatControlAngle=NS,driving_gear=True,long_plan=NS(shouldStop=True,aTarget=-.8),
                  CS=NS(vEgo=17.,aEgo=-.8,canValid=True,latEnabled=True,gasPressed=False,brakePressed=False,
                        steerFaultTemporary=False,steerFaultPermanent=False,steeringPressed=False,leftBlinker=False,rightBlinker=False,
                        leftBlindspot=False,rightBlindspot=False),
                  model_v2=NS(action=NS(desiredCurvature=.004),
                              meta=NS(laneChangeDirection=0,laneChangeState=0)),
                  lat_plan=NS(curvatures=[.005],psis=[],distances=[],mpcSolutionValid=True,
                              useLaneLines=True,lProb=.95,rProb=.95),
                  lane_curve_command=Mock(return_value=(.005,.1)),
                  steer_actuator_delay=.4,position_now=10.,position_guard_used=False,
                  model_lane_guard_used=False,narrow_guard_used=False,effective_lat_smoothing=.1,
                  LaneChangeDirection=NS(left=1,right=2),LaneChangeState=NS(laneChangeStarting=1),
                  time=NS(monotonic=lambda:10.), DT_CTRL=.01, model_right_curve_exit=Mock(return_value=False),
                  smooth_value=Mock(side_effect=lambda value, previous, tau, *, dt: value))

  def run_selection(self):
    self.controls.narrow_guard_used=False
    self.env.update(position_guard_used=False,model_lane_guard_used=False)
    exec(self.code,self.env)

  def test_stop_approach_only_with_fresh_stationary_lead_and_unmodified_model(self):
    self.controls.lanefull_mode_enabled = False
    self.env['CS'].vEgo = 1.8
    self.position.update.return_value = .004

    def enabled():
      self.run_selection()
      return self.approach.update.call_args.kwargs['enabled']

    self.assertTrue(enabled())
    self.env['CS'].steeringPressed = True
    self.assertFalse(enabled())
    self.env['CS'].steeringPressed = False
    self.position.update.return_value = .003
    self.assertFalse(enabled())
    self.position.update.return_value = .004
    lead = self.controls.sm['radarState'].leadOne
    lead.vLead = 2.
    self.assertFalse(enabled())
    lead.vLead = 0.
    self.controls.sm.logMonoTime['radarState'] -= 300_000_000
    self.assertFalse(enabled())

  def test_e2e_uses_direct_model_curvature(self):
    self.controls.e2e_lat = True
    self.env['model_v2'].action.desiredCurvature = .007
    self.run_selection()
    self.assertEqual(self.env['new_desired_curvature'], .007)
    self.assertEqual(self.env['effective_lat_smoothing'], 0.)
    self.env['smooth_value'].assert_not_called()
    self.position.update.assert_not_called()
    self.boundary.update.assert_not_called()
    self.narrow.update.assert_not_called()

  def test_lane_mode_uses_planner_target_and_clears_model_correction(self):
    self.run_selection()
    self.assertEqual(self.env['new_desired_curvature'],.005)
    self.position.update.assert_not_called()
    self.position.reset.assert_called_once()
    self.boundary.update.assert_not_called()
    self.boundary.reset.assert_called_once()
    self.narrow.update.assert_not_called()
    self.narrow.reset.assert_called_once()

  def test_lane_preview_requires_fresh_valid_lines_and_no_conflict(self):
    self.run_selection()
    command = self.env['lane_curve_command']
    self.assertTrue(command.call_args.kwargs['use_mpc_preview'])
    for obj, key, value in ((self.env['CS'], 'leftBlindspot', True), (self.env['CS'], 'rightBlinker', True),
                            (self.env['lat_plan'], 'lProb', .3), (self.env['lat_plan'], 'mpcSolutionValid', False)):
      with patch.object(obj, key, value):
        self.run_selection()
        self.assertFalse(command.call_args.kwargs['use_mpc_preview'])
    self.env['fresh'] = False
    self.run_selection()
    self.assertFalse(command.call_args.kwargs['use_mpc_preview'])

  def test_model_mode_retains_position_and_boundary_corrections(self):
    self.controls.lanefull_mode_enabled=False
    self.run_selection()
    self.assertEqual(self.env['new_desired_curvature'],.003)
    self.position.update.assert_called_once()
    self.boundary.update.assert_called_once()
    self.position.reset.assert_not_called()
    self.boundary.reset.assert_not_called()
    self.env['lane_curve_command'].assert_not_called()

  def test_model_curve_exit_shortens_only_the_existing_filter(self):
    self.controls.lanefull_mode_enabled = False
    self.env['model_right_curve_exit'].return_value = True
    self.run_selection()
    self.env['smooth_value'].assert_called_once_with(.003, .002, .06, dt=.01)
    self.assertEqual(self.env['new_desired_curvature'], .003)

  def test_return_to_lane_mode_drops_previous_guard_state(self):
    self.controls.lanefull_mode_enabled=False
    self.run_selection()
    self.controls.lanefull_mode_enabled=True
    self.run_selection()
    self.assertEqual(self.env['new_desired_curvature'],.005)
    self.position.update.assert_called_once()
    self.position.reset.assert_called_once()

  def test_active_narrow_right_preference_excludes_left_recovery(self):
    self.controls.lanefull_mode_enabled=False
    self.narrow.active=True
    self.run_selection()
    self.assertEqual(self.env['new_desired_curvature'],.004)
    self.position.update.assert_not_called()
    self.position.reset.assert_called_once()
    self.narrow.update.assert_called_once()

  def test_highway_disables_narrow_road_preference(self):
    self.controls.lanefull_mode_enabled=False
    self.controls.sm['kisaNavigation'].naviHighway=True
    self.run_selection()
    self.assertFalse(self.narrow.update.call_args.kwargs['enabled'])


if __name__ == '__main__':
  unittest.main()
