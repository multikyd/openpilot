import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost, valid_preview
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.lead_gap_reserve import apply_lead_gap_cap
from openpilot.selfdrive.modeld.constants import ModelConstants


class Messages(dict):
  def all_checks(self, services):
    return True


class TestE2E(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    # Exercise the planner method without loading the platform MPC solver.
    path = Path(__file__).parents[1] / 'lib/longitudinal_planner.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == '_apply_e2e')
    scope = dict(valid_preview=valid_preview, math=math, time=NS(monotonic=lambda: 10.), ModelConstants=NS(IDX_N=33),
                 ACCEL_MIN=-3.5, ACCEL_MAX=2., apply_lead_gap_cap=apply_lead_gap_cap)
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), scope)
    cls.apply = staticmethod(scope['_apply_e2e'])

  def setUp(self):
    self.planner = NS(accel_boost=AccelBoost(.05), curve_speed=CurveSpeed(.05), CP=NS(openpilotLongitudinalControl=True), mpc=NS(solution_status=0),
                      output_should_stop=False, dt=.05, output_a_target=0.)
    self.cs = NS(e2eRequested=True, e2eMode=3, latEnabled=True, canValid=True, vEgo=20., standstill=False,
                 gasPressed=False, brakePressed=False, steerFaultTemporary=False, steerFaultPermanent=False)
    self.action = NS(desiredAcceleration=-1., desiredCurvature=.001, shouldStop=False)
    self.sm = Messages(carState=self.cs, carControl=NS(latActive=True, longActive=True),
                       vehicleParameters=NS(roll=0.), selfdriveState=NS(personality=log.LongitudinalPersonality.standard),
                       modelV2=NS(action=self.action, velocity=NS(x=[20.]*33), orientationRate=NS(z=[0.]*33),
                                  position=NS(t=list(ModelConstants.T_IDXS), x=[21.*t for t in ModelConstants.T_IDXS])),
                       radarState=NS())
    self.sm.logMonoTime = dict.fromkeys(self.sm, 10_000_000_000)

  def tick(self, accel=.2):
    return self.apply(self.planner, self.sm, True, False, .5, accel, 20., 0.)

  def test_boost_by_gap_and_existing_ceiling(self):
    self.action.desiredAcceleration = 1.
    for profile, expected in (('aggressive', 1.5), ('standard', 1.25), ('relaxed', 1.), ('moreRelaxed', 1.)):
      self.sm['selfdriveState'].personality = getattr(log.LongitudinalPersonality, profile)
      for _ in range(220):
        accel = self.tick(2.)[0]
      self.assertAlmostEqual(accel, expected, places=4)
      self.assertEqual(self.tick(.6)[0], .6)

  def test_curve_ramp_and_roll_compensation(self):
    self.action.desiredAcceleration = .4
    yaw = self.sm['modelV2'].orientationRate.z
    yaw[20] = .15
    self.assertAlmostEqual(self.tick(1.)[0], .375)
    for _ in range(25):
      self.tick(1.)
    self.assertAlmostEqual(self.tick(1.)[0], -.1)
    self.sm['vehicleParameters'].roll = .05
    self.assertAlmostEqual(self.tick(1.)[0], -.075)
    self.cs.e2eRequested = False
    self.assertEqual(self.tick(1.)[0], 1.)
    self.assertEqual(self.planner.curve_speed.accel_offset, 0.)

  def test_stale_roll_or_invalid_preview_resets_filters(self):
    self.action.desiredAcceleration = .3
    self.assertGreater(self.tick(1.)[0], .3)
    self.sm.logMonoTime['vehicleParameters'] = 9_000_000_000
    self.assertEqual(self.tick(1.)[0], .3)
    self.assertEqual(self.planner.accel_boost.bias_filter.x, 0.)
    self.sm.logMonoTime['vehicleParameters'] = 10_000_000_000
    self.sm['modelV2'].position.t[-1] = 0.
    self.assertEqual(self.tick(1.)[0], .3)
    self.sm['modelV2'].position.t = []
    self.assertEqual(self.tick(1.)[0], .3)

  def test_lateral_action_and_limits(self):
    import numpy as np
    from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, smooth_value
    from openpilot.selfdrive.modeld.constants import Plan
    path = Path(__file__).parents[2] / 'modeld/modeld.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'get_action_from_model')
    scope = dict(np=np, log=log, Plan=Plan, ModelConstants=ModelConstants, smooth_value=smooth_value,
                 LONG_SMOOTH_SECONDS=0., MIN_LAT_CONTROL_SPEED=.3, get_accel_from_plan=lambda *a, **kw: (0., False, 0., 0.))
    exec(compile(ast.Module(body=[fn], type_ignores=[]), str(path), 'exec'), scope)
    data = {'plan': np.zeros((1, 33, 32)), 'action': np.array([[.1, .5]])}
    for selected, expected in ((True, .016), (False, .1)):
      action = scope['get_action_from_model'](data, log.ModelDataV2.Action(), .3, .3, 1., 0., .5, e2e_lateral=selected)
      self.assertAlmostEqual(action.desiredCurvature, expected)
      self.assertEqual(action.e2eLateral, selected)
    self.assertEqual(clip_curvature(10., .04, .04, 0., e2e=True), (.03, True))
    self.assertEqual(clip_curvature(10., .04, .04, 0.), (.04, False))
    self.assertAlmostEqual(clip_curvature(10., 0., .05, 0., e2e=True)[0], .0005)

  def test_active_axes_follow_valid_data(self):
    path = Path(__file__).parents[1] / 'controlsd.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    body = next(n.body for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'state_control')
    start = next(i for i, n in enumerate(body) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'ready')
    end = next(i for i, n in enumerate(body) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'self.e2e_active')
    code = compile(ast.Module(body=body[start:end+1], type_ignores=[]), str(path), 'exec')
    self.sm.valid = {'lateralManeuverPlan': False}
    self.sm.logMonoTime['longitudinalPlan'] = 10_000_000_000
    controls = NS(sm=self.sm)
    env = dict(self=controls, CS=self.cs, CC=self.sm['carControl'], long_plan=NS(e2eLongActive=True),
               model_v2=self.sm['modelV2'], mode_now=10., math=math)
    self.action.e2eLateral = True
    for mode in (1, 2, 3):
      self.cs.e2eMode = mode
      self.sm['carControl'].latActive = mode != 2
      self.sm['carControl'].longActive = mode != 1
      exec(code, env)
      self.assertEqual(controls.e2e_mode, mode)
    self.action.e2eLateral = False
    exec(code, env)
    self.assertEqual(controls.e2e_mode, 2)
    env['mode_now'] += .3
    exec(code, env)
    self.assertFalse(controls.e2e_active)

  def test_axes(self):
    self.cs.e2eMode = 1
    self.assertEqual(self.tick()[0], .2)
    self.assertFalse(self.planner.e2e_long_active)
    self.cs.e2eMode = 2
    self.sm['carControl'].latActive = self.cs.latEnabled = False
    self.assertLess(self.tick()[0], 0.)
    self.assertTrue(self.planner.e2e_long_active)

  def test_model_brakes_and_stops(self):
    self.action.shouldStop = True
    self.assertEqual(self.tick()[:2], (-1., 19.5))
    self.assertTrue(self.planner.e2e_long_active and self.planner.output_should_stop)

  def test_stronger_existing_stop_is_preserved(self):
    self.planner.output_should_stop = True
    self.action.desiredAcceleration = 1.
    self.assertEqual(self.tick(-2.), (-2., 20., 0.))
    self.assertTrue(self.planner.output_should_stop)

  def test_disabled_stale_and_invalid_model(self):
    self.cs.e2eRequested = False
    self.assertEqual(self.tick()[0], .2)
    self.cs.e2eRequested = True
    self.sm.logMonoTime['modelV2'] -= 300_000_000
    self.assertEqual(self.tick()[0], .2)
    self.sm.logMonoTime['modelV2'] = 10_000_000_000
    self.action.desiredAcceleration = math.nan
    self.assertEqual(self.tick()[0], .2)
    self.assertFalse(self.planner.e2e_long_active)
