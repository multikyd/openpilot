import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.e2e_auto_gap import E2EAutoGap
from openpilot.selfdrive.controls.lib.e2e_signal_stop import SignalLaunchAssist
from openpilot.selfdrive.controls.lib.stop_approach import LeadTransition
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
    methods = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name in ('_apply_e2e', '_long_inputs_ready', '_select_follow_profile')]
    scope = dict(valid_preview=valid_preview, math=math, time=NS(monotonic=lambda: 10.), ModelConstants=NS(IDX_N=33),
                 XState=NS(e2eStop=4, e2eStopped=5, e2eCruise=2, lead=0), TrafficState=NS(red=1, green=2),
                 ACCEL_MIN=-3.5, ACCEL_MAX=2., apply_lead_gap_cap=apply_lead_gap_cap)
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(path), 'exec'), scope)
    cls.apply = staticmethod(scope['_apply_e2e'])
    cls.ready = staticmethod(scope['_long_inputs_ready'])
    cls.select_gap = staticmethod(scope['_select_follow_profile'])

  def setUp(self):
    self.planner = NS(accel_boost=AccelBoost(.05), curve_speed=CurveSpeed(.05), CP=NS(openpilotLongitudinalControl=True), mpc=NS(solution_status=0),
                      output_should_stop=False, dt=.05, output_a_target=0.)
    self.planner._long_inputs_ready = lambda *args: self.ready(self.planner, *args)
    self.planner.auto_gap = E2EAutoGap()
    self.planner.lead_transition = LeadTransition()
    self.planner.signal_launch_assist = SignalLaunchAssist()
    self.planner.mpc.mode = 'acc'
    self.planner.fcw = self.planner.overtake_active = False
    self.policy = NS(trafficLightDetectMode=0, xState=0)
    self.cs = NS(e2eRequested=True, e2eMode=3, latEnabled=True, canValid=True, vEgo=20., standstill=False,
                 gasPressed=False, brakePressed=False, steerFaultTemporary=False, steerFaultPermanent=False)
    self.action = NS(desiredAcceleration=-1., desiredCurvature=.001, shouldStop=False)
    self.sm = Messages(carState=self.cs, carControl=NS(latActive=True, longActive=True),
                       vehicleParameters=NS(roll=0.), selfdriveState=NS(personality=log.LongitudinalPersonality.standard),
                       modelV2=NS(action=self.action, pairedGreenTransition=False, velocity=NS(x=[20.]*33), orientationRate=NS(z=[0.]*33),
                                  position=NS(t=list(ModelConstants.T_IDXS), x=[21.*t for t in ModelConstants.T_IDXS])),
                       radarState=NS(), controlsState=NS(forceDecel=False), kisaNavigation=NS(signalDisplay=NS()))
    self.sm.logMonoTime = dict.fromkeys(self.sm, 10_000_000_000)

  def tick(self, accel=.2):
    return self.apply(self.planner, self.sm, True, False, .5, accel, 20., 0., self.sm['selfdriveState'].personality, self.policy)

  def test_model_launch_without_signal_obeys_upstream_and_vetoes(self):
    self.cs.cruiseState = NS(standstill=False)
    self.action.launchAcceleration = .04
    self.cs.vEgo = self.cs.steeringAngleDeg = 0.
    self.cs.standstill = True
    self.cs.leftBlinker = self.cs.rightBlinker = self.cs.steeringPressed = self.cs.softHoldActive = False
    self.policy = NS(trafficLightDetectMode=2, soft_hold_active=False, navigation_hold_stop=False,
                     user_stop_distance=-1., desireState=0.)
    self.sm.valid = {}
    self.sm['radarState'] = NS(leadOne=NS(present=False, dRel=5., vRel=0.), leadTwo=NS(present=False))
    light = NS(source='', movement='', straightState=0)
    self.sm['kisaNavigation'] = NS(signalDisplay=light, xTurnInfo=-1, xDistToTurn=-1.)
    model = self.sm['modelV2']
    model.pairedGreenTransition = True
    model.position.y = [0.]*33
    clock = self.apply.__globals__['time']
    self.addCleanup(setattr, clock, 'monotonic', clock.monotonic)
    clock.monotonic = lambda: self.sm.logMonoTime['modelV2']*1e-9

    def frame(red, cap=.8):
      self.policy.xState, self.policy.trafficState = (5, 1) if red else (2, 2)
      self.planner.output_should_stop = self.action.shouldStop = red
      self.action.desiredAcceleration = -.05 if red else .04
      model.position.x = [0.]*33 if red else [.5*t*t for t in ModelConstants.T_IDXS]
      model.velocity.x = [0.]*33 if red else list(ModelConstants.T_IDXS)
      for key in self.sm:
        self.sm.logMonoTime[key] += 50_000_000
      model.timestampEof = self.sm.logMonoTime['modelV2'] - 50_000_000
      return self.tick(cap)[0]

    for obj, key, blocked in ((model, 'pairedGreenTransition', False),
                              (self.sm['radarState'].leadOne, 'present', True), (light, 'straightState', 1),
                              (self.cs, 'leftBlinker', True), (self.planner, 'fcw', True),
                              (self.sm['controlsState'], 'forceDecel', True), (self.policy, 'navigation_hold_stop', True)):
      with self.subTest(key=key):
        for _ in range(21):
          frame(True)
        for _ in range(14):
          result = frame(False)
        self.assertAlmostEqual(result, .45)
        self.assertTrue(self.planner.compensate_launch_delay)
        self.action.launchAcceleration = 0.
        self.assertAlmostEqual(frame(False), .04)
        self.assertTrue(self.planner.compensate_launch_delay)
        self.action.launchAcceleration = .04
        for _ in range(4):
          self.assertAlmostEqual(frame(False), .04)
        for _ in range(8):
          frame(False)
        self.assertAlmostEqual(frame(False, .12), .12)
        self.assertAlmostEqual(frame(False, -.3), -.3)
        self.assertFalse(self.planner.compensate_launch_delay)
        previous = getattr(obj, key)
        setattr(obj, key, blocked)
        self.assertEqual(frame(False), .04)
        self.assertFalse(self.planner.compensate_launch_delay)
        setattr(obj, key, previous)
        self.assertEqual(frame(False), .04)

  def test_launch_horizon_is_local_to_a_fresh_stationary_release(self):
    path = Path(__file__).parents[2] / 'modeld/modeld.py'
    fn = next(n for n in ast.parse(path.read_text(encoding='utf8')).body
              if isinstance(n, ast.FunctionDef) and n.name == 'launch_action_delay')
    scope = dict(LONG_SMOOTH_SECONDS=.3)
    exec(compile(ast.Module(body=[fn], type_ignores=[]), str(path), 'exec'), scope)
    delay = scope['launch_action_delay']
    plan = self.sm['longitudinalPlan'] = log.LongitudinalPlan.new_message(
      modelMonoTime=9_950_000_000, compensateLaunchDelay=True, e2eLongActive=True, allowThrottle=True)
    self.sm.logMonoTime['longitudinalPlan'] = 9_970_000_000
    self.cs.standstill, self.cs.vEgo = True, 0.
    self.cs.cruiseState = NS(standstill=False)
    self.cs.leftBlinker = self.cs.rightBlinker = self.cs.softHoldActive = self.cs.steeringPressed = False
    cp = NS(carFingerprint='HYUNDAI_IONIQ_5_PE', openpilotLongitudinalControl=True, longitudinalActuatorDelay=.5)
    self.assertAlmostEqual(delay(self.sm, 10., .15, True, cp), .8)
    self.assertAlmostEqual(delay(self.sm, 10., .5, True, cp), .8)
    for field, value in (('carFingerprint', 'other'), ('openpilotLongitudinalControl', False),
                         ('longitudinalActuatorDelay', .1), ('longitudinalActuatorDelay', .51),
                         ('longitudinalActuatorDelay', float('nan'))):
      with self.subTest(field=field, value=value):
        other = NS(**{**vars(cp), field: value})
        self.assertAlmostEqual(delay(self.sm, 10., .15, True, other), .45)
    self.assertEqual(delay(self.sm, 10., .15, False, cp), .15)
    self.assertEqual(delay(self.sm, 10., .6, True, cp), .6)
    self.assertEqual(delay(self.sm, 10.2, .15, True, cp), .15)
    for obj, key, value in ((plan, 'shouldStop', True), (plan, 'fcw', True), (plan, 'allowThrottle', False),
                            (plan, 'compensateLaunchDelay', False), (plan, 'modelMonoTime', 9_700_000_000),
                            (self.cs, 'standstill', False), (self.cs, 'gasPressed', True), (self.cs, 'brakePressed', True),
                            (self.cs, 'rightBlinker', True), (self.sm['carControl'], 'longActive', False)):
      with self.subTest(key=key):
        old = getattr(obj, key)
        setattr(obj, key, value)
        self.assertEqual(delay(self.sm, 10., .15, True, cp), .15)
        setattr(obj, key, old)

  def test_confirmed_radar_stop_and_restart_respect_existing_caps(self):
    self.cs.vEgo = 2.5
    self.sm.valid = {}
    self.planner.normal_stop_gap = NS(armed=True, target_gap=2.5)
    radar = self.sm['radarState']
    lead = radar.leadOne = NS(present=True, radar=True, radarTrackId=43, dRel=9.5, modelProb=.99,
                              vRel=-2.6, vLead=-.1, aLeadK=0., dPath=.1)
    radar.leadTwo = lead
    self.action.desiredAcceleration = -1.6
    self.sm['modelV2'].position.x = [0.] * 33
    def tick(accel, allow=True):
      # The planner refreshes the MPC stop flag before each model update.
      self.planner.output_should_stop = False
      self.sm.logMonoTime['radarState'] += 50_000_000
      for k in self.sm:
        self.sm.logMonoTime[k] = self.sm.logMonoTime['radarState']
      return self.apply(self.planner, self.sm, True, False, .2, accel, 1., 0.,
                        self.sm['selfdriveState'].personality, self.policy, allow_transition=allow)[0]

    clock = self.apply.__globals__['time']
    self.addCleanup(setattr, clock, 'monotonic', clock.monotonic)
    clock.monotonic = lambda: self.sm.logMonoTime['radarState'] * 1e-9
    for _ in range(19):
      lead.dRel -= .13
      result = tick(-1.3)
    self.assertGreater(result, -1.6)
    self.assertLessEqual(result, -1.3)
    self.assertEqual(tick(-2.), -2.)
    self.assertEqual(tick(-1., False), -1.6)
    self.cs.standstill = self.action.shouldStop = True
    self.cs.vEgo = lead.vLead = lead.vRel = 0.
    lead.dRel = 4.3
    self.action.desiredAcceleration = 0.
    for _ in range(15):
      self.assertEqual(tick(.8), 0.)
    self.action.shouldStop = False
    self.action.desiredAcceleration = .1
    lead.vLead = lead.vRel = 1.
    lead.dRel = 4.6
    for _ in range(14):
      lead.dRel += .05
      result = tick(.8)
    self.assertAlmostEqual(result, .3)
    self.assertEqual(tick(.12), .12)
    self.assertEqual(tick(-.7), -.7)
    self.sm.valid['leadBrakeObservation'] = True
    self.sm['leadBrakeObservation'] = NS(braking=True, frameMonoTime=self.sm.logMonoTime['radarState'])
    self.assertEqual(tick(.8), .1)
    self.sm.valid.clear()
    lead.radarTrackId += 1
    for _ in range(12):
      self.assertEqual(tick(.8), .1)
    self.action.shouldStop = True
    self.assertEqual(tick(.8), .1)
    self.assertTrue(self.planner.output_should_stop)

  def test_normal_gap_four_adapts_without_applying_model_acceleration(self):
    profiles = log.LongitudinalPersonality
    self.cs.e2eRequested, self.cs.e2eMode = False, 0
    self.sm['selfdriveState'].personality = profiles.moreRelaxed
    self.sm.valid = {}
    self.cs.aEgo = self.policy.desireState = 0.
    self.cs.leftBlinker = self.cs.rightBlinker = False
    lead = NS(present=True, radar=True, radarTrackId=7, dRel=25., vRel=0., aLeadK=0.)
    self.sm['radarState'].leadOne = lead
    clock = self.apply.__globals__['time']
    self.addCleanup(setattr, clock, 'monotonic', clock.monotonic)
    clock.monotonic = lambda: self.sm.logMonoTime['radarState']*1e-9

    def frames(count, kph):
      self.cs.vEgo = lead.vLead = kph / 3.6
      for _ in range(count):
        for key in self.sm.logMonoTime:
          self.sm.logMonoTime[key] += 50_000_000
        profile = self.select_gap(self.planner, self.sm, True, False, False, self.policy)
        result = self.apply(self.planner, self.sm, True, False, .5, .2, 20., 0., profile, self.policy)
        self.assertFalse(self.planner.e2e_long_active)
        self.assertEqual(result, (.2, 20., 0.))
      return profile

    self.assertEqual(frames(1, 10), profiles.relaxed)
    self.assertEqual(frames(45, 10), profiles.standard)
    self.assertEqual(frames(45, 10), profiles.aggressive)
    lead.aLeadK = -1.
    self.assertEqual(frames(1, 10), profiles.relaxed)
    self.assertEqual(self.sm['selfdriveState'].personality, profiles.moreRelaxed)
    self.assertEqual(self.select_gap(self.planner, self.sm, False, False, False, self.policy), profiles.moreRelaxed)
    self.assertEqual(self.planner.auto_gap.level, 0)
    for manual in (profiles.aggressive, profiles.standard, profiles.relaxed):
      self.sm['selfdriveState'].personality = manual
      self.assertEqual(frames(1, 30), manual)
      self.assertEqual(self.planner.auto_gap.level, 0)

  def test_auto_gap_sequence_and_release(self):
    profiles = log.LongitudinalPersonality
    self.sm['selfdriveState'].personality = profiles.moreRelaxed
    self.sm.valid = {}
    lead = NS(present=True, radar=True, radarTrackId=11, dRel=25., vRel=0., aLeadK=0., vLead=3.)
    self.sm['radarState'].leadOne = lead
    self.cs.aEgo = 0.
    self.cs.leftBlinker = self.cs.rightBlinker = False
    auto = self.planner.auto_gap

    def run(kph, frames=1, inhibit=False):
      self.cs.vEgo = lead.vLead = kph / 3.6
      for _ in range(frames):
        self.sm.logMonoTime['radarState'] += 50_000_000
        profile = auto.select(self.sm, True, inhibit)
      self.assertEqual(profile, (profiles.aggressive, profiles.standard, profiles.relaxed)[auto.level-1])
      self.assertEqual(self.sm['selfdriveState'].personality, profiles.moreRelaxed)
      return auto.level

    self.assertEqual(run(10, 40), 3)
    self.assertEqual(run(10, 5), 2)
    self.assertEqual(run(10, 45), 1)
    self.assertEqual(run(18), 1)
    self.assertEqual(run(21), 2)
    self.assertEqual(run(48), 2)
    self.assertEqual(run(50), 3)
    self.assertEqual(run(48, 80), 3)
    self.assertEqual(run(35, 45), 2)
    lead.radarTrackId += 1
    self.assertEqual(run(35), 3)
    for field, value in [('present', False), ('radar', False), ('vRel', -2.), ('aLeadK', -1.),
                         ('dRel', 4.), ('dRel', math.nan)]:
      self.assertEqual(run(10, 95), 1)
      old = getattr(lead, field)
      setattr(lead, field, value)
      self.assertEqual(run(10), 3)
      setattr(lead, field, old)
    self.assertEqual(run(10, 90), 1)
    self.sm.logMonoTime['radarState'] += 300_000_000
    self.assertEqual(run(10), 3)
    self.assertEqual(run(10, 90), 1)
    self.sm.valid['leadBrakeObservation'] = True
    self.sm['leadBrakeObservation'] = NS(braking=True, frameMonoTime=self.sm.logMonoTime['radarState'])
    self.assertEqual(run(10), 3)
    self.assertEqual(run(10, 100), 1)
    self.assertEqual(run(10, inhibit=True), 3)
    self.assertEqual(auto.select(self.sm, False, False), profiles.moreRelaxed)
    self.assertEqual(auto.level, 0)
    for profile in (profiles.aggressive, profiles.standard, profiles.relaxed):
      self.sm['selfdriveState'].personality = profile
      self.assertEqual(auto.select(self.sm, True, False), profile)
      self.assertEqual(auto.level, 0)

  def test_auto_follow_time_slew_and_manual_return(self):
    import numpy as np
    path = Path(__file__).parents[2] / 'kisapilot/driving_policy.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'KisaLongitudinalPolicy')
    names = {'_get_base_t_follow', '_follow_profile_index', '_apply_speed_t_follow_scale',
             '_apply_decel_hold_and_boost_t_follow', '_clip_t_follow', 'get_T_FOLLOW', 'apply_t_follow'}
    cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    scope = dict(np=np, DT_MDL=.05, log=log, DrivingMode=NS(Safe=2))
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(path), 'exec'), scope)
    policy = scope['KisaLongitudinalPolicy']()
    policy.__dict__.update(myDrivingMode=3, mySafeFactor=1., tFollowGap1=.9, tFollowGap2=1.1,
                           tFollowGap3=1.3, tFollowGap4=1.6, enableSpeedTF=0, tFollowDecelBoost=0., t_follow_last=1.6)
    profiles = log.LongitudinalPersonality
    prev = policy.get_T_FOLLOW(profiles.moreRelaxed)
    for profile, target in ((profiles.relaxed, 1.3), (profiles.standard, 1.1), (profiles.aggressive, .9),
                            (profiles.relaxed, 1.3)):
      for _ in range(90):
        current = policy.get_T_FOLLOW(profile, 3., 0., auto_gap=True)
        self.assertLessEqual(abs(current - prev), .005001)
        prev = current
      self.assertAlmostEqual(prev, target)
    self.assertAlmostEqual(policy.get_T_FOLLOW(profiles.aggressive, 3., -.8, auto_gap=True), 1.3)
    self.assertAlmostEqual(policy.get_T_FOLLOW(profiles.aggressive, 3., 0.), .9)

  def test_auto_profile_used_for_boost_and_logged(self):
    self.sm['selfdriveState'].personality = log.LongitudinalPersonality.moreRelaxed
    self.action.desiredAcceleration = 1.
    for _ in range(220):
      result = self.apply(self.planner, self.sm, True, False, .5, 2., 20., 0., log.LongitudinalPersonality.standard, self.policy)
    self.assertAlmostEqual(result[0], 1.25, places=4)
    self.planner.auto_gap.level = 2
    self.action.desiredAcceleration = -.05
    result = self.apply(self.planner, self.sm, True, False, .5, 2., 20., 0., log.LongitudinalPersonality.standard, self.policy)
    self.assertAlmostEqual(result[0], -.05)
    plan = log.LongitudinalPlan.new_message(e2eLongActive=True, e2eAutoGap=2)
    with log.LongitudinalPlan.from_bytes(plan.to_bytes()) as decoded:
      self.assertEqual(decoded.e2eAutoGap, 2)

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
    scope.update(LONG_SMOOTH_SECONDS=.3, get_accel_from_plan=lambda *a, **kw: (.06, False, 0., .8))
    previous = log.ModelDataV2.Action.new_message(desiredAcceleration=-.1)
    for request, expected in ((.1, .06), (.04, .04), (-.1, 0.), (0., 0.)):
      data['action'][0, 1] = request
      result = scope['get_action_from_model'](data, previous, .3, .2, 0., 0., .05)
      self.assertLess(result.desiredAcceleration, 0.)
      self.assertAlmostEqual(result.launchAcceleration, expected)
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
    # Run modeld, planner and controls selection with a single persistent request.
    model_path = Path(__file__).parents[2] / 'modeld/modeld.py'
    tree = ast.parse(model_path.read_text(encoding='utf8'))
    assignment = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) == 'e2e_lateral')
    model_code = compile(ast.Module(body=[assignment], type_ignores=[]), str(model_path), 'exec')
    env.update(cs=self.cs, sm=self.sm)
    for lat, long, expected in ((True, False, 1), (True, True, 3), (False, True, 2), (False, False, 0),
                                (False, True, 2), (True, True, 3)):
      self.cs.latEnabled = self.sm['carControl'].latActive = lat
      self.sm['carControl'].longActive = long
      exec(model_code, env)
      self.action.e2eLateral = env['e2e_lateral']
      self.tick()
      env['long_plan'].e2eLongActive = self.planner.e2e_long_active
      exec(code, env)
      self.assertEqual(controls.e2e_mode, expected)
      self.assertEqual(controls.e2e_active, bool(expected))
    self.action.e2eLateral = False
    exec(code, env)
    self.assertEqual(controls.e2e_mode, 2)
    self.cs.gasPressed = True
    self.cs.e2eMode = 1
    self.sm['carControl'].longActive = False
    for enabled, brake, expected in ((False, False, 1), (True, False, 0), (False, True, 0), (False, False, 1)):
      self.sm['carControl'].enabled = enabled
      self.cs.brakePressed = brake
      exec(model_code, env)
      self.action.e2eLateral = env['e2e_lateral']
      self.tick()
      self.assertFalse(self.planner.e2e_long_active)
      exec(code, env)
      self.assertEqual(controls.e2e_mode, expected)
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
