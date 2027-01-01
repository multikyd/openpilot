from pathlib import Path
import importlib.util
from types import SimpleNamespace as NS
import unittest
import numpy as np

spec=importlib.util.spec_from_file_location('stop_approach_test',Path(__file__).parents[1]/'lib/stop_approach.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)


def lead(**kw):
  d=dict(present=True,radar=True,radarTrackId=59,modelProb=.99,dPath=0.,dRel=20.,vRel=-1.,vLead=5.,aLeadK=-1.2)
  d.update(kw)
  return NS(**d)


class TestStopApproach(unittest.TestCase):
  def test_stationary_to_rolling_estimate_keeps_braking_continuous(self):
    helper = m.LeadTransition()
    car = lead(dRel=9., vLead=-.12, vRel=-2.02, aLeadK=0.)
    radar = NS(leadOne=car, leadTwo=car)

    def tick(frame):
      car.dRel -= .1
      car.vRel = car.vLead - 1.9
      return helper.update(radar, 1.9, -1.1, frame*.05, frame*.05, enabled=True,
                           stopping=False, standstill=False, approach=True, gap=2.5)

    for i in range(14):
      tick(i)
    car.vLead = -.06
    for i in range(14, 19):
      tick(i)
    for i in range(19, 24):
      self.assertAlmostEqual(tick(i), -.7)
    self.assertGreaterEqual(helper.slow_approach, .3)
    car.radarTrackId += 1
    self.assertEqual(tick(24), -1.1)

  def test_e2e_queue_surplus_taper_preserves_normal_gap_and_stop(self):
    helper = m.LeadTransition()
    car = lead(dRel=4.8, vLead=.2, vRel=-.8, aLeadK=-.3)
    radar = NS(leadOne=car, leadTwo=lead(present=False))

    def step(i, gap=2.5, stop=False, still=False):
      car.dRel -= .04
      return helper.update(radar, 1., -.9, i*.05, i*.05, enabled=True,
                           stopping=stop, standstill=still, approach=True, gap=gap)

    for i in range(4):
      self.assertEqual(step(i), -.9)
    self.assertEqual(step(4), -.9)
    for i in range(5, 12):
      result = step(i)
      self.assertLessEqual(result, -1.15/(2.*(car.dRel-2.5-.35)))
    self.assertGreater(result, -.9+helper.approach_trim)
    self.assertEqual(step(12, stop=True), -.9)
    self.assertEqual(step(13, still=True), -.9)
    # The existing stationary fallback still trims by 0.6 m/s³.
    self.assertAlmostEqual(step(14, gap=1.8), -.87)
    car.dRel = 3.1
    for i in range(15, 22):
      self.assertEqual(step(i), -.9)

  def test_rolling_queue_eases_only_excess_model_braking_before_stop(self):
    helper = m.LeadTransition()
    car = lead(dRel=8., vLead=.8, vRel=-.8, aLeadK=-.2, dPath=-.75)
    radar = NS(leadOne=car, leadTwo=car)
    def tick(frame, stopping=False):
      car.dRel -= .04
      return helper.update(radar, 1.6, -.6, frame*.05, frame*.05, enabled=True,
                           stopping=stopping, standstill=False, approach=True, gap=2.5)
    for frame in range(6):
      self.assertEqual(tick(frame), -.6)
    for frame in range(6, 20):
      result = tick(frame)
      self.assertLessEqual(result, -.08)
    self.assertGreater(result, -.6)
    self.assertEqual(tick(20, stopping=True), -.6)
    car.radarTrackId += 1
    self.assertEqual(tick(21), -.6)
    car.dRel = 4.
    for frame in range(22, 32):
      self.assertEqual(tick(frame), -.6)

  def setUp(self):
    self.h=m.StopApproach();self.t=0.;self.distance=20.
  def tick(self,count=1,**kw):
    out=[]
    for _ in range(count):
      self.t+=.05;self.distance-=.05
      values=dict(lead=lead(dRel=self.distance),other=lead(present=False),speed=6.,accel=-.7,
                  desired_distance=10.,stop_distance=3.6,stamp=self.t,now=self.t,enabled=True)
      values.update(kw);out.append(self.h.update(**values))
    return out
  def arm(self):self.tick(50)
  def ease(self,count=20,**kw):
    values=dict(lead=lead(dRel=self.distance-.05,aLeadK=-.5))
    # The same stable stationary distance is valid within the continuity tolerance.
    values.update(kw)
    return self.tick(count,**values)
  def test_stable_braking_then_easing_confirms_and_ramps(self):
    self.arm();a=self.ease(40)
    self.assertEqual(a[:5],[0.]*5);self.assertGreater(a[-1],.4)
    self.assertLessEqual(max(a),.8)
    self.assertLessEqual(max(b-a for a,b in zip(a,a[1:])),.35*.05+1e-9)
  def test_close_moving_queue_can_ease_before_desired_gap_is_fully_restored(self):
    self.arm()
    self.distance = 5.8
    l = lead(dRel=5.8, vLead=2.6, vRel=-.4, aLeadK=-.6)
    self.h.distance, self.h.relative_speed = 5.82, -.4
    values = self.ease(20, lead=l, speed=3., accel=-1.5, desired_distance=7.4)
    self.assertGreater(values[-1], .3)
    self.assertLessEqual(values[-1], .45)
    # Renewed braking immediately returns to the original soft distance goal.
    l.aLeadK = -1.1
    self.assertEqual(self.ease(1, lead=l, speed=3., accel=-1.5, desired_distance=7.4), [0.])

  def test_close_queue_with_insufficient_room_has_no_easing(self):
    self.arm()
    self.h.distance, self.h.relative_speed = 3.52, -.4
    l = lead(dRel=3.5, vLead=2.6, vRel=-.4, aLeadK=-.6)
    self.assertEqual(self.ease(20, lead=l, speed=3., accel=-1.5, desired_distance=7.4), [0.]*20)

  def test_rolling_approach_eases_only_when_its_projected_gap_has_room(self):
    l = lead(dRel=4.25, vLead=1.55, vRel=-.35, aLeadK=-1.2)
    self.ease(25, lead=l, speed=1.9, desired_distance=4.2, stop_distance=3.)
    l.aLeadK = -.25
    values = dict(lead=l, speed=1.9, accel=-.9, desired_distance=4.2, stop_distance=3.)
    self.ease(1, **values)
    out = self.ease(30, **values)
    self.assertGreater(out[-1], .1)
    self.assertLessEqual(max(out), .15*1.9)
    l.dRel = 3.7
    self.assertEqual(self.ease(1, **values), [0.])

  def test_signed_radar_drift_preserves_approach_but_reverse_motion_resets(self):
    self.distance = 9.
    l = lead(dRel=9., vLead=-.16, vRel=-3.36, aLeadK=0.)
    self.ease(15, lead=l, speed=3.2, stop_distance=3.)
    self.assertTrue(self.h.approached_from_distance)
    l.vRel = -2.66
    self.assertAlmostEqual(self.ease(12, lead=l, speed=2.5, stop_distance=3.)[-1], -.5)
    l.vLead = -.4
    self.assertEqual(self.ease(1, lead=l, speed=2.5), [0.])
    self.assertFalse(self.h.approached_from_distance)

  def test_transition_rejects_close_gap_braking_and_unreliable_tracks(self):
    for change in ({'dRel': 4.}, {'aLeadK': -.8}, {'vLead': -.4}, {'modelProb': .8}, {'radar': False}):
      h = m.LeadTransition()
      l = lead(dRel=7., vLead=0., vRel=-2.5, aLeadK=0.)
      radar = NS(leadOne=l, leadTwo=lead(present=False))
      for i in range(20):
        t = i * .05
        for k, v in change.items():
          setattr(l, k, v)
        self.assertEqual(h.update(radar, 2.5, -1.6, t, t, enabled=True, stopping=False,
                                  standstill=False, approach=True, gap=2.5), -1.6)

  def test_fast_departure_confirms_before_four_meters_without_early_acceleration(self):
    helper = m.LeadTransition()
    l = lead(dRel=3.45, vRel=0., vLead=0., aLeadK=0.)
    radar = NS(leadOne=l, leadTwo=lead(present=False))
    def tick(distance, relative, candidate, stopping=False):
      self.t += .05
      l.dRel, l.vRel, l.vLead = distance, relative, relative
      return helper.update(radar, 0., candidate, self.t, self.t, enabled=True, stopping=stopping,
                           standstill=True, approach=False, gap=2.5)
    for _ in range(15):
      self.assertEqual(tick(3.45, 0., -.1, True), -.1)
    for distance in (3.71, 3.76, 3.82, 3.89, 3.97):
      self.assertEqual(tick(distance, 1.3, .3), .3)
    self.assertAlmostEqual(tick(4., 1.6, .34), .34+.45*.05)
    for i in range(1, 8):
      result = tick(4.+.12*i, 2.5, .6)
      if i <= 2:
        self.assertEqual(result, .6)
      else:
        self.assertGreater(result, .6)
        self.assertLessEqual(result, min(.8, .45+.06*i)+1e-9)
    self.assertEqual(tick(4.95, 2.5, .92), .92)
    self.assertEqual(tick(5., 1., .6), .6)
    self.assertEqual(tick(5.05, .1, .2), .2)
    self.assertEqual(tick(5.1, 1., -.1), -.1)

  def test_stationary_lead_does_not_trigger_launch_when_stop_flag_clears(self):
    helper = m.LeadTransition()
    l = lead(dRel=4.5, vRel=0., vLead=0., aLeadK=0.)
    radar = NS(leadOne=l, leadTwo=lead(present=False))
    for i in range(60):
      candidate = -.1 if i < 20 else 0. if i < 40 else .05
      result = helper.update(radar, 0., candidate, i*.05, i*.05, enabled=True, stopping=i < 20,
                             standstill=True, approach=False, gap=2.5)
      self.assertEqual(result, candidate)
      self.assertIsNone(helper.launch_request)

  def test_close_launch_requires_fresh_same_track_and_clearance(self):
    for veto in ('none', 'stop', 'braking', 'new_track', 'other_lead'):
      with self.subTest(veto=veto):
        helper = m.LeadTransition()
        l = lead(dRel=2.4, vRel=.4, vLead=.4, aLeadK=.6)
        radar = NS(leadOne=l, leadTwo=lead(present=False))
        for frame in range(19):
          t = frame * .05
          l.dRel, l.vRel = 2.4 + .065*frame, .4 + .1*frame
          l.vLead = l.vRel
          if frame == 15:
            if veto == 'braking':
              l.aLeadK = -.5
            if veto == 'new_track':
              l.radarTrackId += 1
            if veto == 'other_lead':
              radar.leadTwo = lead(dRel=3.5, radarTrackId=l.radarTrackId+1)
          result = helper.update(radar, 0., .25, t, t, enabled=True,
                                 stopping=veto == 'stop', standstill=True, approach=False, gap=2.5)
          if l.dRel < 3.2 or veto == 'stop' or (frame >= 15 and veto != 'none'):
            self.assertEqual(result, .25)
        if veto == 'none':
          self.assertGreater(result, .25)
          self.assertLess(l.dRel, 4.)

  def test_departure_response_and_handoff(self):
    for veto in ('normal', 'braking', 'closing', 'stop', 'track', 'stale', 'disabled', 'negative'):
      with self.subTest(veto=veto):
        helper = m.LeadTransition()
        l = lead(dRel=3.45, vRel=0., vLead=0., aLeadK=0.)
        radar = NS(leadOne=l, leadTwo=lead(present=False))

        def tick(speed, candidate, *, enabled=True, stopping=False, age=0.):
          self.t += .05
          l.vLead = speed+l.vRel
          return helper.update(radar, speed, candidate, self.t, self.t+age, enabled=enabled,
                               stopping=stopping, standstill=speed < .1, approach=False, gap=2.5)

        for _ in range(15):
          tick(0., -.1, stopping=True)
        l.aLeadK = 2.6
        for i in range(17):
          l.vRel = 1.1+.13*i
          l.dRel += .05*l.vRel
          result = tick(0., .2+.04*i)
        self.assertGreater(result, 1.)
        self.assertAlmostEqual(result, 1.2)
        if veto == 'braking':
          l.aLeadK = -.1
        if veto == 'closing':
          l.vRel = -.1
        if veto == 'track':
          l.radarTrackId += 1
        candidate = -.5 if veto == 'negative' else .95
        handoff = tick(.14, candidate, enabled=veto != 'disabled', stopping=veto == 'stop',
                       age=.25 if veto == 'stale' else 0.)
        if veto != 'normal':
          self.assertEqual(handoff, candidate)
        else:
          self.assertGreater(handoff, candidate)
          self.assertLessEqual(handoff, result)
          for _ in range(15):
            l.dRel += l.vRel*.05
            handoff = tick(.25, candidate)
          self.assertEqual(handoff, candidate)

  def test_new_target_requires_own_history(self):
    self.arm();self.assertEqual(self.ease(20,lead=lead(radarTrackId=60,aLeadK=-.5)),[0.]*20)
  def test_no_braking_history_means_no_change(self):
    self.assertEqual(self.ease(80),[0.]*80)
  def test_strong_braking_and_fast_closing_have_no_bias(self):
    for values in (dict(aLeadK=-1.2),dict(aLeadK=-.5,vRel=-2.2,vLead=3.8)):
      self.setUp();self.arm();self.ease()
      self.assertEqual(self.ease(1,lead=lead(**values)),[0.])
  def test_short_gap_rejects_reference_shift(self):
    self.arm();self.assertEqual(self.ease(30,desired_distance=30.),[0.]*30)
  def test_high_speed_standstill_and_stationary_lead_keep_original_goal(self):
    for kwargs in (dict(speed=12.,lead=lead(aLeadK=-.5,vLead=11.)),dict(speed=.2,lead=lead(aLeadK=-.5,vLead=.1,vRel=-.1)),
                   dict(lead=lead(aLeadK=-.5,vLead=0.,vRel=-6.))):
      self.setUp();self.arm();self.assertEqual(self.ease(20,**kwargs),[0.]*20)
  def test_disabled_stale_and_invalid_data_reset(self):
    for kwargs in (dict(enabled=False),dict(now=100.),dict(speed=float('nan'))):
      self.setUp();self.arm();self.ease()
      self.assertEqual(self.ease(1,**kwargs),[0.]);self.assertEqual(self.h.bias,0.)
  def test_vision_low_probability_and_off_path_are_untouched(self):
    for kwargs in (dict(radar=False),dict(modelProb=.5),dict(dPath=2.)):
      self.setUp();self.arm();self.assertEqual(self.ease(20,lead=lead(aLeadK=-.5,**kwargs)),[0.]*20)
  def test_different_near_second_lead_vetoes(self):
    self.arm();self.assertEqual(self.ease(20,other=lead(radarTrackId=70,dRel=10.)),[0.]*20)
  def test_duplicate_lead_one_and_two_are_not_a_false_veto(self):
    self.arm();l=lead(dRel=self.distance,aLeadK=-.5)
    self.assertGreater(self.ease(30,lead=l,other=l)[-1],0.)
    self.assertFalse(self.h.same_lead(l,lead(radarTrackId=60)))
    self.assertFalse(self.h.same_lead(l,lead(dRel=l.dRel+2.)))
  def test_bias_fades_when_easing_condition_ends(self):
    self.arm();self.ease(40)
    self.assertGreater(self.h.bias,0.)
    self.assertEqual(self.ease(30,accel=.1)[-1],0.)
  def test_duplicate_radar_stamp_cannot_build_confirmation(self):
    self.arm();l=lead(dRel=self.distance,aLeadK=-.5)
    args=dict(lead=l,other=lead(present=False),speed=6.,accel=-.7,desired_distance=10.,stop_distance=3.6,
              stamp=self.t,now=self.t,enabled=True)
    self.assertEqual([self.h.update(**args) for _ in range(100)],[0.]*100)


class TestDistanceReference(unittest.TestCase):
  def ref(self,**kw):
    v=dict(bias=.8,speed_plan=np.array([5.,3.,1.,0.]),lead_speed_plan=np.array([4.,2.,.2,0.]),
           lead_obstacle=np.array([20.,25.,30.,31.]),other_obstacle=np.full(4,100.),
           cruise_obstacle=np.full(4,50.),stop_obstacle=np.full(4,1000.))
    v.update(kw);return m.stop_approach_reference(**v)
  def test_cost_shift_fades_at_predicted_standstill(self):
    r=self.ref();self.assertLess(r[0],0.);self.assertEqual(list(r[2:]),[0.,0.])
    self.assertAlmostEqual(-r[0]*15.,.8)
  def test_other_lead_and_stop_obstacle_keep_original_cost(self):
    for kw in (dict(other_obstacle=np.ones(4)),dict(stop_obstacle=np.ones(4))):
      np.testing.assert_array_equal(self.ref(**kw),np.zeros(4))
  def test_disabled_and_nonfinite_values_are_zero(self):
    for kw in (dict(bias=0.),dict(bias=float('nan')),dict(speed_plan=np.full(4,float('nan')))):
      np.testing.assert_array_equal(self.ref(**kw),np.zeros(4))
  def test_reference_does_not_mutate_input_obstacles(self):
    x=np.array([20.,25.,30.,31.]);self.ref(lead_obstacle=x)
    np.testing.assert_array_equal(x,[20.,25.,30.,31.])


class TestMpcIntegration(unittest.TestCase):
  def test_cost_reference_is_reset_and_only_distance_cost_changes(self):
    import ast
    from unittest.mock import MagicMock
    path=Path(__file__).parents[1]/'lib/longitudinal_mpc_lib/long_mpc.py'
    tree=ast.parse(path.read_text(encoding='utf8'));cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='LongitudinalMpc')
    update=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='_update_soft_stop_reference')
    block=compile(ast.Module(body=update.body,type_ignores=[]),'actual_stop_approach_integration','exec')
    helper=MagicMock();helper.update.return_value=.5;helper.same_lead.return_value=False
    planner=NS(stop_approach=helper,yref=np.zeros((4,6)),v_solution=np.full(4,5.),desired_distance=10.,turn_loss_limit=None,
               max_a=1.,_stop_approach_active=False,params=np.ones((4,8)))
    env=dict(np=np,self=planner,radarstate=NS(leadOne=lead(aLeadK=-.5),leadTwo=lead(present=False)),v_ego=5.,a_ego=-.5,
             stop_distance=3.6,radar_stamp=10.,observation_time=10.,allow_stop_approach=True,mode='acc',reset_state=False,
             driving_policy=NS(xState=0,signal_follow=NS(strength=0.),signal_stop_approach=NS(accel_cap=None)),
             XState=NS(e2eStop=1,e2eStopped=2,e2ePrepare=3),cutin_accel_limit=None,jam_accel=1.,
             lead_speed_trajectory=np.full(4,5.),lead_0_obstacle=np.full(4,20.),
             lead_1_obstacle=np.full(4,100.),cruise_obstacle=np.full(4,50.),x2=np.full(4,1000.),N=3,cloudlog=MagicMock(),
             stop_approach_reference=m.stop_approach_reference)
    exec(block,env)
    self.assertTrue(helper.update.call_args.kwargs['enabled'])
    self.assertTrue(np.all(planner.yref[:,0]<0.))
    np.testing.assert_array_equal(planner.params,np.ones((4,8)))
    np.testing.assert_array_equal(planner.yref[:,1:],np.zeros((4,5)))
    helper.update.return_value=0.;exec(block,env)
    np.testing.assert_array_equal(planner.yref[:,0],np.zeros(4))
    for key,value in (('allow_stop_approach',False),('reset_state',True),('mode','blended'),('cutin_accel_limit',.2)):
      old=env[key];env[key]=value;exec(block,env)
      self.assertFalse(helper.update.call_args.kwargs['enabled'],key);env[key]=old
    env['jam_accel']=.5;exec(block,env)
    self.assertTrue(helper.update.call_args.kwargs['enabled'])
    env['radarstate'].leadOne.vLead=.2;exec(block,env)
    self.assertFalse(helper.update.call_args.kwargs['enabled'])
    env['radarstate'].leadOne.vLead=5.;env['jam_accel']=1.
    env['driving_policy'].signal_follow.strength=.2;exec(block,env)
    self.assertFalse(helper.update.call_args.kwargs['enabled'])


class TestPlannerApproachGate(unittest.TestCase):
  def test_pedals_mode_signals_freshness_and_lateral_override(self):
    import ast
    tree=ast.parse((Path(__file__).parents[1]/'lib/longitudinal_planner.py').read_text(encoding='utf8'))
    expression=next(k.value for n in ast.walk(tree) if isinstance(n,ast.Call) for k in n.keywords if k.arg=='allow_stop_approach')
    code=compile(ast.Expression(body=expression),'actual_planner_stop_gate','eval')
    class SM(dict):
      def all_checks(self,*args):return self.checks
    sm=SM(selfdriveState=NS(enabled=True));sm.checks=True
    cs=NS(gasPressed=False,brakePressed=False,leftBlinker=False,rightBlinker=False,steeringPressed=False,steeringAngleDeg=0.)
    planner=NS(CP=NS(openpilotLongitudinalControl=True),output_should_stop=False)
    driving_policy=NS(desireState=0.,myDrivingMode=NS(value=3))
    env=dict(sm=sm,cs=cs,self=planner,driving_policy=driving_policy,reset_state=False,force_slow_decel=False,fresh=True)
    self.assertTrue(eval(code,env))
    for obj,key,value in [(cs,'gasPressed',True),(cs,'brakePressed',True),(cs,'leftBlinker',True),
                          (cs,'rightBlinker',True),(cs,'steeringPressed',True),(cs,'steeringAngleDeg',40.),
                          (driving_policy,'desireState',1.),(driving_policy.myDrivingMode,'value',1),
                          (driving_policy.myDrivingMode,'value',2),(driving_policy.myDrivingMode,'value',4),
                          (planner,'output_should_stop',True),(sm['selfdriveState'],'enabled',False)]:
      old=getattr(obj,key);setattr(obj,key,value);self.assertFalse(eval(code,env),key);setattr(obj,key,old)
    for key in ('reset_state','force_slow_decel'):
      env[key]=True;self.assertFalse(eval(code,env));env[key]=False
    env['fresh']=False;self.assertFalse(eval(code,env));env['fresh']=True
    sm.checks=False;self.assertFalse(eval(code,env))


class TestTerminalStopRelease(unittest.TestCase):
  def setUp(self):
    self.h=m.TerminalStopRelease()
    self.t=10.
    self.l=lead(dRel=3.,vLead=0.,vRel=-.5,aLeadK=0.)

  def tick(self, count=1, **changes):
    values=dict(lead=self.l,other=lead(present=False),speed=.5,command=-1.2,previous=-1.2,
                stamp=self.t,now=self.t,enabled=True,dt=.01)
    values.update(changes)
    result=None
    for _ in range(count):
      self.t+=.05
      values['stamp']=self.t;values['now']=self.t
      result=self.h.update(**values)
    return result

  def arm(self):
    self.tick(15)

  def test_phase_in_positive_pid_after_gap_brake(self):
    self.l.dRel, self.l.vRel, self.l.vLead = 4.2, -2.2, -.16
    args = dict(speed=2., command=-1.08, acceleration=-1.7)
    self.tick(24, planned=-1.24, **args)
    previous = -1.32
    for i in range(8):
      value = self.tick(previous=previous, planned=-1.19, **args)
      self.assertGreaterEqual(value, -1.19)
      self.assertLessEqual(value, max(-1.19, previous+.020001))
      previous = value
    self.assertAlmostEqual(previous, -1.08)
    self.assertEqual(self.tick(previous=-1.2, planned=-1.3, **args), -1.08)

  def test_crawl_taper_with_positive_pid_needs_confirmed_room(self):
    self.l.dRel, self.l.vRel = 3.1, -.9
    args = dict(speed=.9, command=-.75, previous=-.75, acceleration=-1.25, planned=-.95)
    self.assertEqual(self.tick(**args), -.75)
    self.assertAlmostEqual(self.tick(24, **args), -.735)
    for change in (dict(acceleration=-.8), dict(planned=-1.1), dict(enabled=False)):
      self.assertEqual(self.tick(**dict(args, **change)), -.75)
    self.l.dRel = 2.55
    self.assertEqual(self.tick(25, **args), -.75)
    self.l.dRel = 3.1
    self.l.aLeadK = -.6
    self.assertEqual(self.tick(25, **args), -.75)

  def test_loaded_brake_tapers_toward_normal_gap_first(self):
    args = dict(planned=-1.2, acceleration=-1.3)
    self.l.dRel = 2.7
    self.assertEqual(self.tick(**args), -1.2)
    self.assertAlmostEqual(self.tick(15, **args), -1.185)
    # Allow taper even if holding exactly 2.5 m would mean braking hard.
    self.l.dRel = 2.62
    self.assertAlmostEqual(self.tick(**args), -1.185)
    self.assertEqual(self.tick(planned=-1.25, acceleration=-1.3), -1.2)

  def test_short_reserve_requires_loaded_brakes_and_delay_room(self):
    args = dict(planned=-1.2, acceleration=-1.3)
    self.l.dRel = 2.35
    self.assertAlmostEqual(self.tick(15, **args), -1.185)
    self.assertEqual(self.tick(planned=-1.2, acceleration=-.5), -1.2)
    self.assertEqual(self.tick(other=lead(dRel=2., radarTrackId=60), **args), -1.2)
    self.l.dRel = 2.2
    self.assertEqual(self.tick(15, **args), -1.2)
    self.l.dRel = 1.8
    self.assertEqual(self.tick(15, **args), -1.2)

  def test_trim_pid_excess_only_while_plan_eases_with_room(self):
    self.l.dRel, self.l.vRel = 2.9, -.8
    args = dict(speed=.8, planned=-1., acceleration=-1.4)
    self.assertEqual(self.tick(**args), -1.2)
    self.tick(25, **args)
    previous = -1.2
    for _ in range(10):
      result = self.tick(previous=previous, **args)
      self.assertGreaterEqual(result, previous)
      self.assertLessEqual(result, previous+.015001)
      previous = result
    self.assertAlmostEqual(previous, -1.1)
    self.assertEqual(self.tick(**dict(args, planned=-1.1)), -1.2)
    self.assertEqual(self.tick(**dict(args, acceleration=-.8)), -1.2)
    self.l.dRel, self.l.vRel = 2.5, -1.2
    self.assertEqual(self.tick(25, **dict(args, speed=1.2)), -1.2)

  def test_confirmed_stop_eases_at_bounded_rate_and_stays_negative(self):
    self.arm()
    previous=-1.2
    for _ in range(100):
      result=self.tick(previous=previous)
      self.assertLessEqual(result-previous,.0150001)
      self.assertLessEqual(result,-.5)
      self.assertGreaterEqual(result,-1.2)
      previous=result
    self.assertAlmostEqual(previous,-.5)

  def test_no_release_when_only_shorter_stop_gap_would_fit(self):
    self.arm()
    self.l.dRel = 2.7
    self.assertEqual(self.tick(speed=.5), -1.2)

  def test_insufficient_room_and_high_closing_keep_original_braking(self):
    self.arm()
    self.l.dRel=2.55;self.l.vRel=-1.4
    self.assertEqual(self.tick(speed=1.4),-1.2)

  def test_strong_braking_and_gentle_or_positive_commands_unchanged(self):
    self.arm()
    for command in (-3.,-2.,-.4,0.,.3):
      self.assertEqual(self.tick(command=command),command)

  def test_no_relaxation_for_stale_or_unconfirmed_or_changed_lead(self):
    self.assertEqual(self.tick(),-1.2)
    self.arm()
    self.l.radarTrackId+=1
    self.assertEqual(self.tick(),-1.2)
    self.arm()
    result=self.h.update(self.l,lead(present=False),.5,-1.2,-1.2,self.t,self.t+.3,True,.01)
    self.assertEqual(result,-1.2)

  def test_new_other_obstacle_and_missing_radar_veto_release(self):
    self.arm()
    self.assertEqual(self.tick(other=lead(dRel=3.,radarTrackId=20)),-1.2)
    self.arm();self.l.radar=False
    self.assertEqual(self.tick(),-1.2)

  def test_overlapping_vision_duplicate_does_not_interrupt_release(self):
    self.arm()
    duplicate=lead(radar=False,radarTrackId=-1,dRel=3.3,vRel=-.4,dPath=.05)
    self.assertGreater(self.tick(other=duplicate),-1.2)
    duplicate.dPath=.8
    self.assertEqual(self.tick(other=duplicate),-1.2)

  def test_moving_lead_or_high_speed_cannot_relax(self):
    self.arm();self.l.vLead=.5;self.l.vRel=0.
    self.assertEqual(self.tick(),-1.2)
    self.l.vLead=0.;self.l.vRel=-2.
    self.assertEqual(self.tick(speed=2.),-1.2)

  def test_duplicate_observations_cannot_build_confirmation(self):
    for _ in range(1000):
      result=self.h.update(self.l,lead(present=False),.5,-1.2,-1.2,10.,10.01,True,.01)
    self.assertEqual(result,-1.2)
    self.assertEqual(self.h.confirm,0.)

  def test_stronger_terminal_request_can_ease_after_lead_has_settled(self):
    self.tick(30)
    self.assertGreater(self.tick(command=-2.5,previous=-2.5),-2.5)
    self.assertLessEqual(self.tick(command=-2.5,previous=-2.5),-2.485+1e-9)

  def test_strong_terminal_release_requires_long_confirmation_and_ended_lead_braking(self):
    self.arm()
    self.assertEqual(self.tick(command=-2.5,previous=-2.5),-2.5)
    self.tick(30);self.l.aLeadK=-1.
    self.assertEqual(self.tick(command=-2.5,previous=-2.5),-2.5)
    self.l.aLeadK=0.;self.l.vRel=-1.
    self.assertEqual(self.tick(speed=1.,command=-2.5,previous=-2.5),-2.5)

  def test_strong_terminal_request_cannot_ease_without_stopping_room(self):
    self.tick(30);self.l.dRel=2.55;self.l.vRel=-1.2
    # Closing speed includes radar evidence, even when measured ego speed is low.
    self.assertEqual(self.tick(command=-2.5,previous=-2.5),-2.5)
    self.l.aLeadK=float('nan')
    self.assertEqual(self.tick(command=-2.5,previous=-2.5),-2.5)

  def test_actual_longcontrol_update_applies_release_only_before_hold(self):
    import ast
    tree=ast.parse((Path(__file__).parents[1]/'lib/longcontrol.py').read_text(encoding='utf8'))
    nodes=[n for n in tree.body if isinstance(n,(ast.ClassDef,ast.FunctionDef))]
    states=NS(off=0,stopping=1,starting=2,pid=3)
    cushion_spec=importlib.util.spec_from_file_location('cushion_fixture',Path(__file__).parents[1]/'lib/final_stop_cushion.py')
    cushion_module=importlib.util.module_from_spec(cushion_spec);cushion_spec.loader.exec_module(cushion_module)
    env=dict(np=np,DT_CTRL=.01,LongCtrlState=states,FinalStopCushion=cushion_module.FinalStopCushion)
    exec(compile(ast.Module(body=nodes,type_ignores=[]),'actual_longcontrol','exec'),env)
    obj=env['LongControl'].__new__(env['LongControl'])
    obj.CP=NS(brand='hyundai',vEgoStarting=.5,startingState=False,stopAccel=-.5,
              longitudinalTuning=NS(kpBP=[0],kiBP=[0]),stoppingDecelRate=.8)
    obj.long_control_state=states.pid;obj.last_output_accel=-1.2;obj.terminal_stop_release=self.h
    obj.final_stop_cushion=cushion_module.FinalStopCushion()
    obj.readParamCount=0;obj.stopping_accel=-.5;obj.use_accel_pid=False
    obj.pid=NS(update=lambda *args,**kwargs:-1.2,reset=lambda:None)
    cs=NS(standstill=False,softHoldActive=0,vEgo=.5,aEgo=-.8,brakePressed=False,gasPressed=False,
          steeringPressed=False,leftBlinker=False,rightBlinker=False,cruiseState=NS(standstill=False))
    plan=NS(aTarget=-1.2,vTargetNow=0.,jTargetNow=0.,shouldStop=False,
            fcw=False,xState=0,longitudinalPlanSource='lead0')
    radar=NS(leadOne=self.l,leadTwo=lead(present=False))
    self.arm();self.t+=.05
    output,_,_=obj.update(True,cs,plan,(-3.5,2.),0.,radar,
                         radar_stamp=self.t,observation_time=self.t,terminal_stop_ready=True)
    self.assertAlmostEqual(output,-1.185)
    obj.long_control_state=states.stopping;plan.shouldStop=True
    self.t+=.05
    output,_,_=obj.update(True,cs,plan,(-3.5,2.),0.,radar,
                         radar_stamp=self.t,observation_time=self.t,terminal_stop_ready=True)
    self.assertAlmostEqual(output,-1.185)

    # Exercise the actual new taper after entering stopping at the final crawl.
    obj.CP.stopAccel=obj.stopping_accel=-2.
    cs.vEgo=.25;self.l.vRel=-.25;self.l.dRel=2.4
    obj.long_control_state=states.pid;plan.shouldStop=False
    for _ in range(16):
      self.t+=.05
      obj.update(True,cs,plan,(-3.5,2.),0.,radar,radar_stamp=self.t,
                 observation_time=self.t,terminal_stop_ready=True)
    previous=float(obj.last_output_accel)
    plan.shouldStop=True;self.t+=.05
    output,_,_=obj.update(True,cs,plan,(-3.5,2.),0.,radar,radar_stamp=self.t,
                         observation_time=self.t,terminal_stop_ready=True)
    self.assertAlmostEqual(output,previous+.006)
    # KYD: Cruise can win the first MPC node even with the same confirmed lead.
    plan.longitudinalPlanSource = 'cruise'
    plan.e2eLongActive = plan.hasLead = True
    plan.aTarget = -.2
    self.l.dRel = 4.3
    obj.last_output_accel = -.8
    for _ in range(14):
      self.t += .05
      previous = obj.last_output_accel
      output, _, _ = obj.update(True, cs, plan, (-3.5, 2.), 0., radar, self.t, self.t, True)
    self.assertAlmostEqual(output, previous+.006)
    plan.e2eLongActive = False
    previous = output
    self.t += .05
    output, _, _ = obj.update(True, cs, plan, (-3.5, 2.), 0., radar, self.t, self.t, True)
    self.assertAlmostEqual(output, previous-.008)
    # At standstill the original .8 m/s^3 hold build resumes; soft hold stays native.
    cs.standstill=True;cs.vEgo=0.;self.l.vRel=0.;self.t+=.05
    previous=float(output)
    output,_,_=obj.update(True,cs,plan,(-3.5,2.),0.,radar,radar_stamp=self.t,
                         observation_time=self.t,terminal_stop_ready=True)
    self.assertAlmostEqual(output,previous-.008)
    cs.softHoldActive=1;self.t+=.05
    output,_,_=obj.update(True,cs,plan,(-3.5,2.),0.,radar,radar_stamp=self.t,
                         observation_time=self.t,terminal_stop_ready=True)
    self.assertEqual(output,-2.)

    from openpilot.selfdrive.controls.lib.e2e_signal_stop import signal_stop_cushion
    env['signal_stop_cushion'] = signal_stop_cushion
    cs.standstill = False
    cs.softHoldActive = 0
    cs.e2eRequested = cs.canValid = True
    cs.vEgo = .24
    plan.xState = 3
    plan.aTarget = -.6
    plan.e2eLongActive = True
    radar.leadOne = lead(present=False)
    for room, standstill, age, expected in [(1., False, 0., -.794), (0., False, 0., -.808),
                                             (1., True, 0., -.808), (1., False, .21, -.808)]:
      plan.e2eStopRoom = room
      cs.standstill = standstill
      obj.last_output_accel = -.8
      output, _, _ = obj.update(True, cs, plan, (-3.5, 2.), 0., radar, self.t-age, self.t, True)
      self.assertAlmostEqual(output, expected)

  def test_actual_controller_gate_keeps_hold_events_and_pedals(self):
    import ast
    from pathlib import Path
    tree=ast.parse((Path(__file__).parents[1]/'lib/longcontrol.py').read_text(encoding='utf8'))
    call=next(n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and
              isinstance(n.func.value,ast.Attribute) and n.func.value.attr=='terminal_stop_release')
    expression=next(k.value for k in call.keywords if k.arg=='enabled')
    code=compile(ast.Expression(body=expression),'actual_terminal_stop_gate','eval')
    gate=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_stop_assist_allowed')
    scope={}
    exec(compile(ast.Module(body=[gate],type_ignores=[]),'actual_stop_assist','exec'),scope)
    controller=NS(CP=NS(brand='hyundai'),long_control_state='pid')
    controller._stop_assist_allowed=scope['_stop_assist_allowed'].__get__(controller)
    plan=NS(fcw=False,xState=0,longitudinalPlanSource='lead0')
    cs=NS(gasPressed=False,brakePressed=False,steeringPressed=False,leftBlinker=False,rightBlinker=False)
    env=dict(self=controller,CS=cs,long_plan=plan,LongCtrlState=NS(pid='pid'),
             terminal_stop_ready=True,active=True,holding=False)
    self.assertTrue(eval(code,env))
    for obj,key,value in [(controller.CP,'brand','toyota'),(controller,'long_control_state','stopping'),
                          (plan,'fcw',True),(plan,'xState',1),(plan,'longitudinalPlanSource','cruise'),
                          (cs,'gasPressed',True),(cs,'brakePressed',True),(cs,'steeringPressed',True),
                          (cs,'leftBlinker',True),(cs,'rightBlinker',True)]:
      old=getattr(obj,key);setattr(obj,key,value)
      self.assertFalse(eval(code,env),key)
      setattr(obj,key,old)
    for key,value in (('terminal_stop_ready',False),('active',False),('holding',True)):
      old=env[key];env[key]=value;self.assertFalse(eval(code,env),key);env[key]=old


if __name__=='__main__':unittest.main()
