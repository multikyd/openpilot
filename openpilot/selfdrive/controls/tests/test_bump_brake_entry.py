import ast
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from openpilot.selfdrive.controls.lib.bump_brake_entry import BumpBrakeEntry


class TestBumpBrakeEntry(unittest.TestCase):
  def setUp(self):
    self.h=BumpBrakeEntry()

  def tick(self,t=100.,**kwargs):
    args=dict(now=t,distance=100.,target=30./3.6,speed=60./3.6,
              desired=-2.,previous=0.,measured=0.,active=True,enabled=True)
    args.update(kwargs)
    return self.h.update(**args)

  def test_large_target_drop_starts_with_bounded_acceleration_change(self):
    a=self.tick()
    self.assertAlmostEqual(a,-.075)
    prev=a
    for i in range(1,40):
      a=self.tick(100.+i*.05,previous=prev,measured=prev)
      self.assertGreaterEqual(a-prev,-1.5*.05-1e-9)
      prev=a
    self.assertAlmostEqual(a,-2.)
    self.assertTrue(self.h.running)

  def test_a_following_increase_in_braking_is_still_ramped(self):
    first = self.tick(distance=125., desired=-.025)
    self.assertAlmostEqual(first,-.025)
    second = self.tick(100.05,distance=124.,desired=-.09,previous=first,measured=first)
    self.assertAlmostEqual(second,-.09)
    third = self.tick(100.1,distance=123.,desired=-1.3,previous=second,measured=second)
    self.assertAlmostEqual(third,second-self.h.JERK*.05)

  def test_brake_pedal_ends_softening_for_this_approach(self):
    first = self.tick()
    unsoftened = self.tick(100.05, distance=99., previous=first, measured=first, active=True, enabled=False)
    self.assertEqual(unsoftened,-2.)
    self.assertEqual(self.tick(100.1,distance=98.,previous=first,measured=first),-2.)

  def test_late_bump_keeps_full_braking_immediately(self):
    self.assertEqual(self.tick(distance=20.),-2.)
    self.assertTrue(self.h.done)

  def test_existing_or_new_lead_priority_cannot_rearm_mid_bump(self):
    self.tick()
    self.assertEqual(self.tick(100.05,enabled=False),-2.)
    self.assertEqual(self.tick(100.10),-2.)

  def test_non_bump_has_no_effect(self):
    self.assertEqual(self.tick(active=False),-2.)
    self.assertFalse(self.h.seen)

  def test_bump_passage_releases_without_acceleration_delay(self):
    self.tick()
    self.assertEqual(self.tick(100.05,active=False,desired=1.),1.)

  def test_already_at_target_does_not_soften(self):
    self.assertEqual(self.tick(speed=8.),-2.)

  def test_waits_for_actual_brake_entry(self):
    self.assertEqual(self.tick(desired=0.),0.)
    self.assertFalse(self.h.running)
    self.assertAlmostEqual(self.tick(100.05),-.075)

  def test_new_bump_gets_separate_entry(self):
    self.tick(distance=20.)
    self.assertGreater(self.tick(100.05,distance=120.),-2.)

  def test_stale_or_invalid_inputs_never_soften(self):
    self.tick()
    self.assertEqual(self.tick(102.),-2.)
    self.setUp()
    self.assertEqual(self.tick(distance=float('nan')),-2.)

  def test_idealized_60_to_30_approach_keeps_distance_reserve(self):
    speed=60./3.6;target=30./3.6;distance=82.;accel=0.;dt=.05
    for i in range(160):
      before=speed
      accel=self.h.update(100.+i*dt,distance,target,speed,-2.,accel,accel,
                          active=True,enabled=True)
      speed=max(target,speed+accel*dt)
      distance-=(before+speed)*.5*dt
      if speed<=target+1e-6:break
    self.assertAlmostEqual(speed,target)
    self.assertGreater(distance,3.)

  def test_closer_bump_adds_braking_with_bounded_onset(self):
    common = dict(speed=50./3.6, desired=-.5, previous=-.5, measured=-.5, response_delay=.5)
    self.assertEqual(self.tick(distance=85., **common), -.5)
    for i in range(1, 30):
      previous = common['previous']
      accel = self.tick(100.+i*.05, distance=30.-i*.4, **common)
      self.assertLess(accel, previous)
      self.assertGreaterEqual(accel, previous-self.h.JERK*.05-1e-9)
      common['previous'] = accel
      if accel == -2.:
        break
    self.assertEqual(accel, -2.)

  def test_small_speed_excess_gets_progressive_braking_near_the_bump(self):
    common = dict(speed=35./3.6, desired=-.15, previous=-.15, measured=-.15, response_delay=.5)
    self.assertEqual(self.tick(distance=70., **common), -.15)
    far = self.tick(100.05, distance=28., **common)
    near = self.tick(100.10, distance=19., **dict(common, previous=far))
    self.assertLess(near, far)
    self.assertGreaterEqual(near, far-self.h.JERK*.05-1e-9)
    self.assertEqual(self.tick(100.15, distance=9., **dict(common, speed=30./3.6)), -.15)

  def test_no_grade_advance_before_original_gate(self):
    def onset(speed, pitch, measured):
      h = BumpBrakeEntry()
      for i in range(100):
        distance = 60. - i*.05*speed/3.6
        a = h.update(100.+i*.05, distance, 30./3.6, speed/3.6, -.4, -.4, measured,
                     active=True, enabled=True, response_delay=.5, pitch=pitch)
        if a < -.40001:
          return distance
      self.fail("no braking correction")

    self.assertGreater(onset(40, -.05, -.1), onset(35, -.05, -.1))
    for pitch in (-.05, 0., .05, float('nan'), float('inf'), .4):
      self.assertEqual(onset(38, pitch, -.1), onset(38, None, -.1))
    self.assertAlmostEqual(onset(38, -.05, -.1), 60. - 52*.05*38/3.6)

  def test_no_extra_braking_if_base_request_reaches_target(self):
    # The four-metre reserve would call for extra braking, but the predicted
    # crossing is already below the target.
    self.assertEqual(self.tick(distance=18., speed=10., desired=-.9, previous=-.9,
                               measured=-.9, response_delay=.5), -.9)
    self.assertLess(self.h.crossing_speed, 30./3.6)

  def test_final_taper_only_releases_supplement(self):
    previous = self.tick(99.95, distance=5., speed=10., desired=-.5, previous=-1.425, measured=-.5, response_delay=.5)
    values = []
    for i in range(10):
      a = self.tick(100.+i*.05, distance=4.5-.5*i, speed=10., desired=-.5,
                    previous=previous, measured=-.5, response_delay=.5)
      self.assertGreaterEqual(a, previous-1e-9)
      self.assertLessEqual(a, -.5)
      previous = a
      values.append(a)
    self.assertGreater(len(set(values)), 4)
    self.assertEqual(values[-1], -.5)

  def test_small_error_releases_before_actuator_delay_and_does_not_rearm(self):
    args = dict(speed=9., desired=-.3, measured=-.9, response_delay=.5)
    prev = self.tick(100., distance=8., previous=-.6, **args)
    self.assertLess(prev, -.3)
    a = self.tick(100.05, distance=5.4, previous=prev, **args)
    self.assertTrue(self.h.releasing)
    self.assertGreater(a, prev)
    self.assertLessEqual(a, -.3)
    # A position jump within the same approach must not rebuild the trim.
    b = self.tick(100.1, distance=9., previous=a, **dict(args, measured=0.))
    self.assertGreaterEqual(b, a)

  def test_no_new_trim_during_final_release(self):
    self.assertEqual(self.tick(distance=2., speed=11., desired=-.4, previous=-.4,
                               measured=-.4, response_delay=.5), -.4)
    self.assertEqual(self.tick(100.05, distance=1.5, speed=11., desired=-2.6, previous=-.4,
                               measured=-.4, response_delay=.5), -2.6)

  def test_delayed_response_is_not_a_persistent_deficit(self):
    for i in range(35):
      self.tick(100.+i*.05, desired=-.8, previous=-.8 if i > 10 else 0.,
                measured=-.8 if i >= 20 else 0., response_delay=.5, pitch=-.05)
      self.assertEqual(self.h.shortfall, 0.)

  def test_shortfall_resets_and_respects_braking_limits(self):
    for i in range(40):
      self.tick(100.+i*.05, distance=50., speed=11., previous=-.5, measured=-.1,
                desired=-.5, pitch=-.05, response_delay=.5)
    self.assertGreater(self.h.shortfall, .3)
    self.assertLessEqual(self.h.shortfall, .5)
    args = dict(distance=15., speed=11., previous=-.5, measured=-.1, desired=-.5,
                pitch=-.05, response_delay=.5, max_decel=.55)
    self.assertAlmostEqual(self.tick(102., **args), -.55)
    self.assertEqual(self.tick(102.05, **dict(args, desired=-2.5)), -2.5)
    self.assertEqual(self.tick(102.10, enabled=False, **args), -.5)
    self.assertEqual(self.tick(102.15, **args), -.5)
    self.tick(102.20, active=False, **args)
    self.assertEqual(self.h.shortfall, 0.)
    self.assertFalse(self.h.requests)

  def test_downhill_with_lag_and_existing_brake_request(self):
    v, distance = 37.26/3.6, 30.
    queue = [-.5]*10
    previous = -.5
    for i in range(120):
      measured = queue.pop(0) + .3
      desired = -.5 if v > 30./3.6 else 0.
      a = self.tick(100.+i*.05, distance=distance, speed=v, previous=previous, measured=measured,
                    desired=desired, pitch=-.04, response_delay=.5, brake_only=True)
      self.assertLessEqual(a, desired)
      self.assertGreaterEqual(a, -2.)
      previous = a
      queue.append(a)
      distance -= v*.05 + .5*measured*.05**2
      v += measured*.05
      if distance <= 0.:
        break
    self.assertLessEqual(distance, 0.)
    self.assertAlmostEqual(v*3.6, 30., delta=.5)

  def test_extra_braking_respects_planner_floor_and_disengagement(self):
    common = dict(distance=20., speed=50./3.6, desired=-.5, previous=-.8,
                  measured=-.5, response_delay=.5, max_decel=.8)
    self.assertEqual(self.tick(**common), -.8)
    self.assertEqual(self.tick(100.05, enabled=False, **common), -.5)
    self.assertEqual(self.tick(100.10, **common), -.5)
    self.assertEqual(self.tick(100.15, active=False, **common), -.5)

  def test_extra_braking_does_not_reduce_a_stronger_planner_request(self):
    self.assertEqual(self.tick(distance=15., speed=50./3.6, desired=-2.5, response_delay=.5), -2.5)

  def test_planner_lead_and_stop_caps_remain_after_entry(self):
    p=Path(__file__).resolve().parents[1]/'lib/longitudinal_planner.py'
    tree = ast.parse(p.read_text(encoding='utf-8'))
    planner = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'LongitudinalPlanner')
    update = next(n for n in planner.body if isinstance(n, ast.FunctionDef) and n.name == 'update')
    text = ast.unparse(update)
    self.assertLess(text.index('self._apply_bump_entry('), text.index('self.lead_gap_reserve.update('))
    self.assertLess(text.index('self._apply_bump_entry('), text.index('self.normal_stop_gap.update('))
    entry = next(n for n in planner.body if isinstance(n, ast.FunctionDef) and n.name == '_apply_bump_entry')
    sources = NS(cruise=0, lead0=1, lead1=2, e2e=4)
    scope = dict(log=NS(LongitudinalPlan=NS(LongitudinalPlanSource=sources)), CV=NS(KPH_TO_MS=1/3.6),
                 time=NS(monotonic=lambda: 100.02), cloudlog=NS(event=lambda *a, **kw: None))
    exec(compile(ast.Module(body=[entry], type_ignores=[]), str(p), 'exec'), scope)
    cs = NS(gasPressed=False, brakePressed=False, vEgo=10., aEgo=0.)
    nav = NS(desiredSource='bump', bumpControlTarget=30., bumpSpeedCap=30., bumpControlDistance=18.)

    class Messages(dict):
      def all_checks(self, keys):
        return True

    for source, lead1, lead2 in ((0, True, False), (0, False, True), (1, False, False), (2, True, True)):
      sm = Messages(radarState=NS(leadOne=NS(present=lead1), leadTwo=NS(present=lead2)), carControl=NS(longActive=True))

      def run(request, stamp=100.008, fcw=False, stop=False):
        sm.logMonoTime = {'kisaNavigation': int(stamp*1e9)}
        obj = NS(CP=NS(openpilotLongitudinalControl=True, longitudinalActuatorDelay=.5),
                 mpc=NS(mode='acc', source=source), output_should_stop=stop, fcw=fcw,
                 bump_brake_entry=BumpBrakeEntry(), output_a_target=0., dt=.05,
                 j_desired_trajectory=[0.], _bump_entry_limited=False)
        return scope[entry.name](obj, sm, 100., True, cs, nav, False, False, -2., .2, request, cs.vEgo)[0]

      with self.subTest(source=source, lead1=lead1, lead2=lead2):
        self.assertAlmostEqual(run(0.), -.075)
        self.assertEqual(run(-2.6), -2.6)
        self.assertEqual(run(0., stamp=99.6), 0.)
        self.assertEqual(run(0., stamp=100.1), 0.)
        self.assertEqual(run(0., fcw=True), 0.)
        self.assertEqual(run(0., stop=True), 0.)
        nav.bumpControlDistance = 80.
        self.assertEqual(run(-1.5), -1.5)
        self.assertEqual(run(0.), 0.)
        nav.bumpControlDistance = 18.

  def test_lead_dropout_does_not_resume_softening(self):
    self.assertEqual(self.tick(brake_only=True), -2.)
    self.assertEqual(self.tick(100.05, brake_only=False), -2.)
    self.assertLess(self.tick(100.10, distance=18., speed=10., desired=0., response_delay=.5), 0.)

  def test_late_approach_with_actuator_lag(self):
    speed, distance, target = 38./3.6, 50., 30./3.6
    queue = [0.] * 10
    previous = 0.
    for i in range(140):
      measured = queue.pop(0)
      command = self.h.update(100.+i*.05, distance, target, speed, 0., previous, measured,
                              active=True, enabled=True, brake_only=True, response_delay=.5)
      if distance > 35.:
        self.assertEqual(command, 0.)
      self.assertGreaterEqual(command, max(-2., previous-.075)-1e-9)
      queue.append(command)
      previous = command
      distance -= speed*.05
      speed += measured*.05
      if distance <= 1.:
        break
    self.assertLessEqual(distance, 1.)
    self.assertAlmostEqual(speed*3.6, 30., delta=1.)


if __name__=='__main__':unittest.main()
