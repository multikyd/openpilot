import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
import numpy as np

spec = importlib.util.spec_from_file_location('turn_exit_helper', Path(__file__).parents[1]/'lib/turn_exit_recovery.py')
helper = importlib.util.module_from_spec(spec)
spec.loader.exec_module(helper)


def lead(**kwargs):
  values = dict(present=False, dRel=50., vRel=2., aLeadK=0., radar=False)
  values.update(kwargs)
  return NS(**values)


class TestTurnExitRecovery(unittest.TestCase):
  def setUp(self):
    self.guard = helper.TurnExitRecovery()
    self.time = 0.

  def tick(self, count=1, **kwargs):
    values = dict(enabled=True, v_ego=6., steering_angle=-120., curvature=.04,
                  preview=.05, far_preview=.02, normal_max=.8, target_speed=15., leads=(lead(), lead()))
    values.update(kwargs)
    outputs = []
    for _ in range(count):
      self.time += .05
      outputs.append(self.guard.update(now=self.time, **values))
    return outputs

  def arm(self, side=-1):
    self.tick(15, steering_angle=120.*side, curvature=-side*.04, preview=-side*.05)

  def exit(self, count=30, **kwargs):
    values = dict(steering_angle=-15., curvature=.004, preview=.004, far_preview=.003)
    values.update(kwargs)
    return self.tick(count, **values)

  def test_straight_driving_does_not_raise_configured_limit(self):
    self.assertEqual(self.exit(200), [.8]*200)

  def test_both_turn_directions_recover_after_confirmation(self):
    for side in (-1, 1):
      self.setUp(); self.arm(side)
      values = self.exit(25, steering_angle=15.*side, curvature=-side*.004, preview=-side*.004)
      self.assertEqual(values[:2], [.8]*2)
      self.assertGreater(values[-1], 1.2)
      self.assertLessEqual(max(values), 1.25+1e-9)
      self.assertLessEqual(max(b-a for a,b in zip(values,values[1:])), .45*.05/.6+1e-9)

  def test_brief_turn_does_not_arm(self):
    self.tick(4)
    self.assertEqual(self.exit(), [.8]*30)

  def test_steering_or_curvature_alone_does_not_arm(self):
    for kwargs in (dict(preview=.001), dict(steering_angle=-10.)):
      self.setUp(); self.tick(30, **kwargs)
      self.assertEqual(self.exit(), [.8]*30)

  def test_unwinding_alone_does_not_override_upcoming_bend(self):
    self.arm()
    self.assertEqual(self.exit(far_preview=.06), [.8]*30)
    self.assertEqual(self.exit(preview=.04), [.8]*30)

  def test_remaining_large_steering_blocks_recovery(self):
    self.arm()
    self.assertEqual(self.exit(steering_angle=-70.), [.8]*30)

  def test_close_closing_braking_or_invalid_lead_vetoes_in_either_slot(self):
    for obstacle in (lead(present=True,dRel=15.),lead(present=True,vRel=-1.),
                     lead(present=True,aLeadK=-1.),lead(present=True,dRel=float('nan'))):
      for index in (0, 1):
        self.setUp(); self.arm(); self.exit()
        leads = [lead(),lead()]; leads[index] = obstacle
        self.assertEqual(self.exit(1,leads=leads), [.8])
        self.assertEqual(self.guard.strength,0.)

  def test_far_receding_vision_lead_is_allowed(self):
    self.arm()
    self.assertGreater(self.exit(leads=(lead(present=True),lead()))[-1],.8)

  def test_disable_or_stale_update_clears_recovery(self):
    self.arm(); self.exit()
    self.assertEqual(self.exit(1,enabled=False),[.8])
    self.assertEqual(self.exit(),[.8]*30)
    self.arm(); self.time += 1.
    self.assertEqual(self.exit(),[.8]*30)

  def test_nonfinite_preview_or_missing_headroom_cancels(self):
    for kwargs in (dict(preview=float('nan')),dict(far_preview=float('inf')),dict(target_speed=6.5)):
      self.setUp(); self.arm(); self.exit()
      self.assertEqual(self.exit(1,**kwargs),[.8])
      self.assertEqual(self.guard.strength,0.)

  def test_new_bend_cancels_active_recovery(self):
    self.arm(); self.exit()
    self.assertEqual(self.exit(1,steering_angle=50.),[.8])
    self.assertEqual(self.guard.strength,0.)

  def test_window_expires_and_cannot_retrigger_on_straight(self):
    self.arm(); values=self.exit(180)
    self.assertGreater(max(values),.8)
    self.assertEqual(values[-20:],[.8]*20)

  def test_existing_higher_limit_is_preserved(self):
    self.arm()
    self.assertEqual(self.exit(normal_max=2.),[2.]*30)

  def test_deceleration_limit_is_never_raised(self):
    self.arm()
    self.assertEqual(self.exit(normal_max=-.2),[-.2]*30)


  def test_uncertain_preview_pauses_without_extending_window(self):
    self.arm(); self.exit()
    until = self.guard.until
    self.assertEqual(self.exit(10, far_preview=.06), [.8]*10)
    self.assertEqual(self.guard.strength,0.)
    self.assertEqual(self.guard.until,until)
    values = self.exit(30)
    self.assertEqual(values[:2],[.8]*2)
    self.assertGreater(values[-1],.8)
    self.assertEqual(self.guard.until,until)

  def test_close_lead_during_turn_does_not_erase_turn_history(self):
    self.arm()
    self.assertEqual(self.exit(10,leads=(lead(present=True,dRel=15.),lead())),[.8]*10)
    self.assertGreater(self.exit()[-1],.8)

  def test_recovery_starts_while_wheel_is_still_unwinding(self):
    self.arm()
    values = self.exit(8, steering_angle=38.)
    self.assertEqual(values[:2], [.8]*2)
    self.assertGreater(values[3], .8)
    self.assertLessEqual(max(values), 1.25+1e-9)

  def test_unwinding_does_not_bypass_lateral_acceleration_gate(self):
    self.arm()
    self.assertEqual(self.exit(15, steering_angle=38., curvature=.03), [.8]*15)


class TestPlannerRecoveryIntegration(unittest.TestCase):
  def setUp(self):
    import ast
    from unittest.mock import MagicMock
    root = Path(__file__).parents[1]/'lib'
    tree = ast.parse((root/'longitudinal_planner.py').read_text(encoding='utf8'))
    cls = next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='LongitudinalPlanner')
    update = next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='update')
    start = next(i for i,n in enumerate(update.body) if isinstance(n,ast.Assign) and
                 isinstance(n.targets[0],ast.Name) and n.targets[0].id=='now')-1
    end = next(i for i,n in enumerate(update.body[start:],start) if isinstance(n,ast.If) and
               isinstance(n.test,ast.Name) and n.test.id=='reset_state')
    self.block = compile(ast.Module(body=update.body[start:end],type_ignores=[]),'actual_planner_recovery','exec')
    class SM(dict):
      def all_checks(self,*args,**kwargs): return self.valid_checks
    sm = self.sm = SM(carState=NS(gasPressed=False,brakePressed=False,steeringPressed=True,steeringAngleDeg=15.,leftBlinker=False,rightBlinker=False),
                      kisaNavigation=NS(xTurnInfo=0,xDistToTurn=0,naviConnected=False,naviHighway=False),
                      controlsState=NS(curvature=.004,desiredCurvature=.004),selfdriveState=NS(enabled=True),
                      radarState=NS(leadOne=lead(),leadTwo=lead()),
                      modelV2=NS(orientationRate=NS(z=[0.]*33),velocity=NS(x=[0.]*33)))
    sm.valid_checks = True;sm.logMonoTime={n:10_000_000_000 for n in ('carState','radarState','modelV2','kisaNavigation')}
    self.driving_policy = NS(desireState=0.,myDrivingMode=NS(value=3),xState=0,
                     signal_follow=NS(strength=0.),
                     get_cruise_accel=lambda speed:1.)
    recovery = MagicMock();recovery.update.return_value=1.5;recovery.strength=.8
    recovery.progress=NS(heading=0.)
    self.planner = NS(CP=NS(openpilotLongitudinalControl=True),mpc=NS(mode='acc',t_follow=1.5),dt=.05,overtake_active=False,
                      launch_follow=NS(update=lambda **kw:kw['normal_max'],extra=0.),_launch_follow_active=False,
                      overtake_acceleration=NS(update=lambda value,*args:value),
                      turn_exit_recovery=recovery,_turn_exit_active=False,output_should_stop=False)
    self.env = dict(np=np,self=self.planner,sm=sm,driving_policy=self.driving_policy,overtake=None,reset_state=False,force_slow_decel=False,
                    v_ego=6.,v_cruise=15.,ModelConstants=NS(IDX_N=33),
                    XState=NS(e2eStop=1,e2eStopped=2,e2ePrepare=3),cloudlog=MagicMock(),
                    get_future_curvature=lambda *args,**kwargs:.004,A_CRUISE_MIN=-2.,ACCEL_MIN=-3.5,ACCEL_MAX=2.,
                    limit_accel_in_turns=lambda speed,curve,limits,lat:[limits[0],min(.9,limits[1])])

  def enabled(self):
    exec(self.block,self.env)
    return self.planner.turn_exit_recovery.update.call_args.kwargs['enabled']

  def test_auto_pass_raises_acc_ceiling_before_curve_limit_and_resets_on_hazards(self):
    import ast
    import math
    from openpilot.selfdrive.controls.lib.overtake_plan import OvertakeAcceleration

    path = Path(__file__).parents[1]/'lib/longitudinal_planner.py'
    method = next(n for n in ast.walk(ast.parse(path.read_text(encoding='utf8')))
                  if isinstance(n, ast.FunctionDef) and n.name == '_pass_recovery_allowed')
    env = dict(math=math, XState=self.env['XState'])
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), env)
    planner, sm = self.planner, self.sm
    planner._pass_recovery_allowed = lambda *args: env['_pass_recovery_allowed'](planner, *args)
    planner.cutin_anticipation = NS(limit=None)
    planner.overtake_acceleration = OvertakeAcceleration()
    planner.fcw = False
    planner.turn_exit_recovery.update.return_value = .7
    self.driving_policy.navigation_hold_stop = False
    sm['carControl'] = NS(latActive=True, longActive=True)
    sm['controlsState'].forceDecel = False
    sm['modelV2'].action = NS(shouldStop=False)
    sm.logMonoTime = {k: 10_000_000_000 for k in sm}
    cs, nav = sm['carState'], sm['kisaNavigation']
    cs.vEgo, cs.vCruise, cs.canValid = 27., 110., True
    cs.leftBlindspot = cs.steeringPressed = False
    nav.naviHighway, nav.roadLimitSpeedValid, nav.roadLimitSpeedRaw = True, True, 110
    self.env.update(v_ego=27., v_cruise=110./3.6, overtake=NS(recovery_allowed=True))

    def ceiling():
      exec(self.block, self.env)
      return self.env['accel_limits'][1]

    self.assertAlmostEqual(ceiling(), .7075)
    for _ in range(50):
      ceiling()
    self.assertEqual(self.env['accel_limits'][1], 1.)
    self.assertEqual(self.env['accel_limits_turns'][1], .9)
    self.assertEqual(self.env['v_cruise'], 110./3.6)
    for obj, name, value in ((sm['radarState'].leadOne, 'present', True), (sm['radarState'].leadTwo, 'present', True),
                             (sm['controlsState'], 'forceDecel', True), (sm['modelV2'].action, 'shouldStop', True),
                             (planner, 'fcw', True), (planner.cutin_anticipation, 'limit', .2),
                             (cs, 'brakePressed', True), (cs, 'vCruise', 98.), (nav, 'roadLimitSpeedValid', False),
                             (self.env['overtake'], 'recovery_allowed', False)):
      with self.subTest(name=name):
        original = getattr(obj, name)
        setattr(obj, name, value)
        self.assertEqual(ceiling(), .7)
        setattr(obj, name, original)
        self.assertAlmostEqual(ceiling(), .7075)
    sm.logMonoTime['carControl'] -= 300_000_000
    self.assertEqual(ceiling(), .7)

  def test_lateral_acceleration_cap_still_follows_recovery(self):
    self.assertTrue(self.enabled())
    self.assertEqual(self.env['accel_limits_turns'],[-2.,.9])

  def test_stale_navigation_disables_heading_progress_but_not_normal_exit(self):
    self.sm['kisaNavigation'].naviConnected=True
    self.sm['kisaNavigation'].xTurnInfo=2
    self.sm['kisaNavigation'].xDistToTurn=10
    self.assertTrue(self.enabled())
    self.assertTrue(self.planner.turn_exit_recovery.update.call_args.kwargs['nav_fresh'])
    self.sm.logMonoTime['kisaNavigation']=9_000_000_000
    self.assertTrue(self.enabled())
    self.assertFalse(self.planner.turn_exit_recovery.update.call_args.kwargs['nav_fresh'])

  def test_signal_stop_pedal_and_eco_gates(self):
    cases = [(self.driving_policy.signal_follow,'strength',.2),
             (self.sm['carState'],'gasPressed',True),(self.sm['carState'],'brakePressed',True),
             (self.driving_policy.myDrivingMode,'value',1),(self.driving_policy.myDrivingMode,'value',2),
             (self.driving_policy,'xState',1),(self.driving_policy,'desireState',1.),
             (self.planner,'output_should_stop',True),
             (self.sm['selfdriveState'],'enabled',False)]
    for obj,key,value in cases:
      old=getattr(obj,key);setattr(obj,key,value)
      self.assertFalse(self.enabled(),key)
      setattr(obj,key,old)

  def test_invalid_checks_missing_preview_reset_and_force_decel_gate(self):
    self.sm.valid_checks=False;self.assertFalse(self.enabled());self.sm.valid_checks=True
    self.sm['modelV2'].velocity.x=[];self.assertFalse(self.enabled());self.sm['modelV2'].velocity.x=[0.]*33
    self.env['reset_state']=True;self.assertFalse(self.enabled());self.env['reset_state']=False
    self.env['force_slow_decel']=True;self.assertFalse(self.enabled());self.env['force_slow_decel']=False
    self.sm.logMonoTime['radarState']-=1_000_000_000;self.assertFalse(self.enabled())

  def test_blended_mode_does_not_enable_recovery(self):
    self.planner.mpc.mode='blended'
    self.assertFalse(self.enabled())

  def test_real_launch_helper_in_planner_recovers_only_after_confirmed_departure(self):
    path=Path(__file__).parents[1]/'lib/launch_follow.py'
    spec=importlib.util.spec_from_file_location('real_launch_in_planner',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    self.planner.launch_follow=module.LaunchFollow()
    self.planner.turn_exit_recovery.update.return_value=1.
    self.planner.turn_exit_recovery.strength=0.
    self.env['v_ego']=0.
    self.env['get_future_curvature']=lambda *a,**kw:0.
    self.env['limit_accel_in_turns']=lambda speed,curve,limits,lat:limits
    self.sm['carState'].steeringPressed=False
    self.sm['carState'].steeringAngleDeg=0.
    front=NS(present=True,radar=True,radarTrackId=40,modelProb=.99,dPath=0.,
             dRel=3.,vRel=0.,vLead=0.,aLeadK=0.)
    self.sm['radarState'].leadOne=front
    self.planner.output_should_stop=True
    def step(index):
      self.sm.logMonoTime={key:int((10.+index*.05)*1e9) for key in self.sm.logMonoTime}
      exec(self.block,self.env)
    for i in range(15):step(i)
    self.assertTrue(self.planner.launch_follow.armed)
    self.assertEqual(self.env['accel_limits_turns'][1],1.)
    self.planner.output_should_stop=False
    front.vLead=front.vRel=2.
    for i in range(15,55):
      front.dRel+=.1
      step(i)
    self.assertGreater(self.env['accel_limits_turns'][1],1.)
    self.assertLessEqual(self.env['accel_limits_turns'][1],1.35)
    self.env['force_slow_decel']=True
    step(55)
    self.assertEqual(self.env['accel_limits_turns'][1],1.)

  def test_left_launch_tracks_close_stop_but_never_releases_it(self):
    path = Path(__file__).parents[1]/'lib/launch_follow.py'
    spec = importlib.util.spec_from_file_location('left_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    self.planner.launch_follow = module.LaunchFollow()
    self.planner.turn_exit_recovery.update.return_value = 1.5
    self.planner.turn_exit_recovery.strength = 0.
    self.planner.fcw = self.driving_policy.navigation_hold_stop = False
    self.env['limit_accel_in_turns'] = lambda speed, curve, limits, lat: limits
    self.sm['modelV2'].action = NS(shouldStop=False, desiredAcceleration=.8)
    cs = self.sm['carState']
    cs.steeringPressed = cs.e2eRequested = False
    cs.standstill = True
    nav = self.sm['kisaNavigation']
    nav.naviConnected, nav.xTurnInfo, nav.xDistToTurn, nav.desiredSource = True, 1, 54, 'atc'
    nav.signalDisplay = NS(source='TMAP', movement='left', leftState=2, leftRemain=30.)
    front = self.sm['radarState'].leadOne = lead(present=True, radar=True, radarTrackId=38, modelProb=.99,
                                               dPath=0., dRel=1.65, vRel=0., vLead=0., aLeadK=0.)
    self.env['v_ego'] = -1e-8
    def step(age=0.):
      stamp = self.sm.logMonoTime['modelV2'] + 50_000_000
      self.sm.logMonoTime = dict.fromkeys(self.sm.logMonoTime, stamp)
      self.sm.logMonoTime['kisaNavigation'] -= int(age*1e9)
      front.dRel += .05*front.vRel
      exec(self.block, self.env)
      return self.env['accel_limits_turns'][1]

    self.planner.output_should_stop = True
    for _ in range(16):
      self.assertEqual(step(), 1.5)
    self.assertTrue(self.planner.launch_follow.armed)
    self.assertEqual(step(.44), 1.5)
    front.vLead = front.vRel = 2.
    for _ in range(15):
      self.assertEqual(step(), 1.5)
    cs.leftBlinker = True
    self.planner.output_should_stop = False
    for _ in range(10):
      self.assertEqual(step(), 1.5)
    cs.standstill = False
    self.env['v_ego'] = .8
    front.vLead = 2.8
    self.assertGreater(step(), 1.5)
    cs.steeringAngleDeg = -25.6
    self.assertEqual(step(), 1.5)
    cs.steeringAngleDeg = -10.
    self.assertGreater(step(), 1.5)
    for obj, key, value in ((self.planner, 'fcw', True), (self.planner, 'output_should_stop', True),
                            (self.driving_policy, 'navigation_hold_stop', True),
                            (self.sm['modelV2'].action, 'shouldStop', True), (front, 'aLeadK', -.1)):
      previous = getattr(obj, key)
      setattr(obj, key, value)
      self.assertEqual(step(), 1.5)
      setattr(obj, key, previous)
      self.assertGreater(step(), 1.5)
    self.assertEqual(step(.4), 1.5)
    self.assertGreater(step(), 1.5)
    nav.signalDisplay.leftState = 1
    self.assertEqual(step(), 1.5)
    self.assertFalse(self.planner.launch_follow.armed)

  def test_mpc_comfort_change_is_disabled_when_a_safety_cap_binds(self):
    import ast
    import numpy as np
    from unittest.mock import MagicMock
    tree=ast.parse((Path(__file__).parents[1]/'lib/longitudinal_mpc_lib/long_mpc.py').read_text(encoding='utf8'))
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='LongitudinalMpc')
    update=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='update')
    start=next(i for i,n in enumerate(update.body) if isinstance(n,ast.Assign) and
               isinstance(n.targets[0],ast.Name) and n.targets[0].id=='exit_strength')
    block=compile(ast.Module(body=update.body[start:start+3],type_ignores=[]),'actual_mpc_cost_recovery','exec')
    mpc=NS(max_a=1.5,turn_loss_limit=None,set_weights=MagicMock())
    env=dict(np=np,self=mpc,driving_policy=NS(jerk_factor_apply=.7,aChangeCostStarting=10.),
             turn_exit_strength=1.,mode='acc',reset_state=False,cruise_max_a=1.5,
             prev_accel_constraint=True,personality=0)
    exec(block,env)
    self.assertAlmostEqual(mpc.set_weights.call_args.kwargs['jerk_factor'],.455)
    for cap,loss in ((.3,None),(1.5,.5)):
      env['cruise_max_a']=cap;mpc.turn_loss_limit=loss
      exec(block,env)
      self.assertEqual(mpc.set_weights.call_args.kwargs['jerk_factor'],.7)


if __name__ == '__main__':
  unittest.main()
