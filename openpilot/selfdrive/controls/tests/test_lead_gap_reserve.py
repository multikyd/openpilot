import unittest
from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.lead_gap_reserve import LeadBrakePreview, LeadGapReserve, apply_lead_gap_cap, brake_light_accel_cap


class TestLeadBrakePreview(unittest.TestCase):
  def setUp(self):
    self.preview = LeadBrakePreview()
    self.lead = SimpleNamespace(present=True, radar=True, radarTrackId=7, dRel=22., vLead=14.6,
                                dPath=.1, modelProb=.99, vRel=-.4, aLeadK=-1.)

  def tick(self, ms, *, stamp=None, previous=0., plan=.1, enabled=True, lit=True, speed=15.):
    now = 10. + ms/1000
    obs = SimpleNamespace(braking=lit, radarTrackId=7, distance=22., frameMonoTime=10_000_000_000 + ms*1_000_000)
    return self.preview.update(obs, self.lead, speed, now, now if stamp is None else stamp,
                               plan, previous, .05, enabled=enabled)

  def test_coast_before_radar_braking(self):
    self.lead.aLeadK = self.lead.vRel = 0.
    self.lead.vLead = 15.
    self.assertAlmostEqual(self.tick(0, previous=.1), .055)
    for t in range(50, 500, 50):
      self.assertEqual(self.tick(t), 0.)

  def test_distinct_radar_frames_and_recovery(self):
    self.assertEqual(self.tick(0), 0.)
    self.assertEqual(self.tick(50, stamp=10.), 0.)
    self.assertEqual(self.tick(105), 0.)
    self.assertAlmostEqual(self.tick(155), -.045)
    self.assertAlmostEqual(self.tick(205, lit=False, previous=-.045), -.005)
    self.assertIsNone(self.tick(255, plan=-2., previous=-.005))

  def test_reset_on_override_and_track_change(self):
    self.tick(0)
    self.tick(50)
    self.assertIsNone(self.tick(110, enabled=False))
    self.assertEqual(self.tick(160), 0.)
    self.lead.radarTrackId = 8
    self.assertIsNone(self.tick(215, previous=.2, plan=.2))

  def test_radar_alone_and_invalid_inputs(self):
    for ms in range(0, 500, 50):
      self.assertIsNone(self.tick(ms, lit=False))
    self.assertIsNone(self.tick(500, stamp=10.2))
    self.assertIsNone(self.tick(550, speed=17.))
    self.lead.dPath = float("nan")
    self.assertIsNone(self.tick(600))

  def test_bound_and_stronger_braking(self):
    prev = 0.
    for t in range(0, 1000, 50):
      cap = self.tick(t, previous=prev, plan=0.)
      prev = 0. if cap is None else cap
      self.assertGreaterEqual(prev, -.2)
    self.assertLess(prev, 0.)
    self.assertIsNone(self.tick(1000, previous=prev, plan=-1.5))


class TestLeadGapReserve(unittest.TestCase):
  def setUp(self):
    self.helper = LeadGapReserve()
    self.lead = SimpleNamespace(present=True, radar=False, radarTrackId=-1, modelProb=.99,
                                dRel=5., vRel=0., vLead=10., aLeadK=0., dPath=0.)
    self.time = 0.

  def tick(self, count=1, enabled=True, speed=10., previous_accel=None):
    result = None
    for _ in range(count):
      self.time += .05
      result = self.helper.update(self.lead, speed, .9, 3.6, self.time, self.time, enabled,
                                  previous_accel=previous_accel)
    return result

  def test_vision_equal_speed_still_restores_short_gap(self):
    self.assertLess(self.tick(80), -1.5)

  def test_confirmation_before_new_target_braking(self):
    self.assertIsNone(self.tick(10))

  def test_decelerating_lead_builds_small_moving_reserve(self):
    self.lead.radar = True
    self.lead.radarTrackId = 41
    self.lead.dRel = 14.4
    self.lead.vRel = -.8
    self.lead.vLead = 11.2
    self.lead.aLeadK = -.35
    # Follow a physically consistent range slope, instead of a frozen obstacle.
    for _ in range(40):
      self.lead.dRel -= .8*.05
      cap = self.tick(speed=12.)
    self.assertLess(cap, -.5)

  def test_slower_radar_lead_adds_early_braking_before_the_gap_is_short(self):
    self.lead.radar = True
    self.lead.radarTrackId = 41
    self.lead.dRel = 10.8
    self.lead.vRel = -.5
    self.lead.vLead = 5.0
    self.lead.aLeadK = -.65
    output = .25
    for _ in range(55):
      self.lead.dRel -= .5 * .05
      cap = self.tick(speed=5.5, previous_accel=output)
      if cap is not None:
        self.assertGreaterEqual(cap, output - .4 * .05 - 1e-9)
        output = min(.25, cap)
    self.assertAlmostEqual(output, -.55 * .65 - .30 * .5)
    self.assertEqual(apply_lead_gap_cap(-1.5, 4., -1., cap, 5.5, .25, -1.5, .05),
                     (-1.5, 4., -1.))
    self.assertIsNone(self.tick(speed=1.9))

  def test_slowing_radar_lead_can_add_gentle_braking_at_34_kph(self):
    speed = 34. / 3.6
    self.lead.radar = True
    self.lead.radarTrackId = 47
    self.lead.dRel = 19.
    self.lead.vRel = -.5
    self.lead.vLead = speed - .5
    self.lead.aLeadK = -.45
    output = 0.
    for _ in range(23):
      self.lead.dRel -= .5 * .05
      cap = self.tick(speed=speed, previous_accel=output)
      if cap is not None:
        self.assertGreaterEqual(cap, output - .4 * .05 - 1e-9)
        output = min(0., cap)
    self.assertLess(output, -.15)
    self.assertIsNone(self.tick(speed=speed, enabled=False, previous_accel=output))

  def test_low_speed_closing_gap_reacts_to_early_lead_deceleration(self):
    self.lead.radar = True
    self.lead.radarTrackId = 34
    self.lead.dRel = 7.2
    self.lead.vRel = -.2
    self.lead.vLead = 3.3
    self.lead.aLeadK = -.24
    self.assertIsNone(self.tick(4, speed=3.5, previous_accel=.12))
    cap = self.tick(12, speed=3.5, previous_accel=.12)
    self.assertAlmostEqual(cap, .10)
    self.lead.aLeadK = 0.
    self.assertIsNone(self.tick(speed=3.5, previous_accel=cap))

  def test_fresh_brake_light_on_same_lead_only_caps_positive_acceleration(self):
    self.lead.radar, self.lead.radarTrackId = True, 34
    self.lead.dRel, self.lead.vRel, self.lead.vLead, self.lead.aLeadK = 7., -.2, 3.2, -.25
    observation = SimpleNamespace(braking=True, radarTrackId=34, frameMonoTime=10_000_000_000, distance=7.)
    cap = brake_light_accel_cap(observation, self.lead, 3.4, 10.1, .12, .05)
    self.assertAlmostEqual(cap, .09)
    self.assertEqual(brake_light_accel_cap(observation, self.lead, 3.4, 10.1, -.1, .05), 0.)
    self.assertEqual(apply_lead_gap_cap(-1., 3., 0., cap, 3.4, .2, -.8, .05), (-1., 3., 0.))
    self.assertIsNone(brake_light_accel_cap(observation, self.lead, 3.4, 10.3, .12, .05))
    observation.radarTrackId = 35
    self.assertIsNone(brake_light_accel_cap(observation, self.lead, 3.4, 10.1, .12, .05))

  def test_brake_light_speed_limit(self):
    self.lead.radar, self.lead.radarTrackId = True, 34
    self.lead.vRel, self.lead.aLeadK = -.2, -.25
    observation = SimpleNamespace(braking=True, radarTrackId=34, frameMonoTime=10_000_000_000, distance=self.lead.dRel)
    self.lead.vLead = 30. / 3.6 + self.lead.vRel
    self.assertAlmostEqual(brake_light_accel_cap(observation, self.lead, 30. / 3.6, 10.1, .12, .05), .09)
    self.lead.vLead = 30.1 / 3.6 + self.lead.vRel
    self.assertIsNone(brake_light_accel_cap(observation, self.lead, 30.1 / 3.6, 10.1, .12, .05))

  def test_stronger_existing_braking_preserved(self):
    cap = self.tick(80)
    self.assertEqual(apply_lead_gap_cap(-3., 4., -1., cap, 10., .2, -3., .05), (-3., 4., -1.))

  def test_velocity_and_jerk_follow_added_cap(self):
    a, v, j = apply_lead_gap_cap(-.4, 10., 1., -1., 10., .2, -.9, .05)
    self.assertEqual(a, -1.)
    self.assertAlmostEqual(v, 9.8)
    self.assertAlmostEqual(j, -2.)

  def test_easing_radar_lead_releases_comfort_braking_with_projected_room(self):
    speed = 41. / 3.6
    self.lead.radar, self.lead.radarTrackId = True, 47
    self.lead.dRel, self.lead.vRel, self.lead.vLead, self.lead.aLeadK = 13.5, -1.1, speed-1.1, -.45
    for _ in range(35):
      self.lead.dRel -= .035
      cap = self.tick(speed=speed)
    self.assertLess(cap, -.65)
    self.lead.vRel, self.lead.vLead, self.lead.aLeadK = -.55, speed-.55, -.25
    previous = self.helper.cap
    for _ in range(13):
      self.lead.dRel -= .55*.05
      self.time += .05
      cap = self.helper.update(self.lead, speed, .9, 3., self.time, self.time, True,
                               desired_distance=18., planned_accel=-.6, previous_accel=cap)
      self.assertLessEqual(self.helper.cap-previous, .06+1e-9)
      previous = self.helper.cap
    self.assertGreater(cap, -.6)
    self.assertEqual(apply_lead_gap_cap(-.6, speed, 0., cap, speed, .2, -.6, .05)[0], -.6)
    self.lead.aLeadK = -1.1
    self.time += .05
    cap = self.helper.update(self.lead, speed, .9, 3., self.time, self.time, True,
                             desired_distance=18., planned_accel=-1.6, previous_accel=-.6)
    self.assertEqual(apply_lead_gap_cap(-1.6, speed, 0., cap, speed, .2, -.6, .05)[0], -1.6)

  def test_no_action_at_generous_gap(self):
    self.lead.dRel = 40.
    self.assertIsNone(self.tick(80))

  def test_smooth_build_and_release(self):
    self.tick(80)
    previous = self.helper.cap
    self.lead.vRel = .6
    self.lead.vLead = 10.6
    for _ in range(70):
      self.tick()
      self.assertLessEqual(abs(self.helper.cap-previous), .35*.05+1e-9)
      previous = self.helper.cap

  def test_stale_frozen_sample_clears_cap(self):
    self.tick(80)
    self.assertIsNone(self.helper.update(self.lead, 10., .9, 3.6, self.time, self.time+.21, True))

  def test_repeated_sample_does_not_integrate(self):
    self.tick(80);before = self.helper.cap
    for _ in range(20):
      self.helper.update(self.lead, 10., .9, 3.6, self.time, self.time, True)
    self.assertEqual(self.helper.cap, before)

  def test_driver_override_reset(self):
    self.tick(80)
    self.assertIsNone(self.tick(enabled=False))
    self.assertEqual(self.helper.cap, 0.)

  def test_low_confidence_or_side_target_rejected(self):
    self.lead.modelProb = .94
    self.assertIsNone(self.tick(80))
    self.lead.modelProb = .99;self.lead.dPath = 2.
    self.assertIsNone(self.tick(80))

  def test_large_distance_jump_requires_new_confirmation(self):
    self.tick(80);self.lead.dRel = 2.
    self.assertIsNone(self.tick())
    self.assertEqual(self.helper.confirm, 0.)

  def test_radar_track_switch_requires_confirmation(self):
    self.lead.radar=True;self.lead.radarTrackId=1
    self.tick(80);self.lead.radarTrackId=2
    self.assertIsNone(self.tick())

  def test_standstill_and_invalid_inputs_are_not_modified(self):
    self.assertIsNone(self.tick(80,speed=.5))
    self.lead.dRel=float('nan')
    self.assertIsNone(self.tick(80))

  def recovery_tick(self, desired=2., planned=.7, relative=2., lead_accel=0.):
    self.time += .05
    self.lead.vRel, self.lead.vLead, self.lead.aLeadK = relative, 10.+relative, lead_accel
    self.lead.dRel += relative*.05
    return self.helper.update(self.lead, 10., .9, 3.6, self.time, self.time, True,
                              desired_distance=desired, planned_accel=planned)

  def test_opening_safe_gap_releases_faster_and_hands_over_smoothly(self):
    self.tick(80)
    previous = self.helper.cap
    released_positive = False
    for _ in range(100):
      cap = self.recovery_tick()
      output = .7 if cap is None else min(.7, cap)
      self.assertLessEqual(output-previous, .9*.05+1e-8)
      released_positive |= cap is not None and cap > 0.
      previous = output
    self.assertTrue(released_positive)
    self.assertIsNone(cap)

  def test_opening_without_full_mpc_room_never_allows_positive_cap(self):
    self.tick(80);previous = self.helper.cap
    for _ in range(25):
      self.recovery_tick(desired=50.)
      self.assertLessEqual(self.helper.cap-previous, 1.2*.05+1e-8)
      self.assertLessEqual(self.helper.cap,0.)
      self.assertFalse(self.helper.releasing)
      previous = self.helper.cap

  def test_decelerating_lead_does_not_get_fast_release(self):
    self.tick(80);previous = self.helper.cap
    for _ in range(25):
      self.recovery_tick(lead_accel=-.5)
      self.assertLessEqual(self.helper.cap-previous, .35*.05+1e-8)
      self.assertFalse(self.helper.releasing)
      previous = self.helper.cap

  def test_recovery_never_overrides_stronger_mpc_braking(self):
    self.tick(80)
    for _ in range(60):
      cap = self.recovery_tick(planned=-2.)
      self.assertEqual(apply_lead_gap_cap(-2., 5., -1., cap, 10., .2, -2., .05), (-2., 5., -1.))

  def test_no_recovery_from_invalid_plan_or_repeated_observation(self):
    self.tick(80)
    for _ in range(25):self.recovery_tick(desired=float('nan'))
    self.assertFalse(self.helper.releasing)
    before = self.helper.recovery_confirm
    self.helper.update(self.lead,10.,.9,3.6,self.time,self.time,True,desired_distance=0.,planned_accel=.7)
    self.assertEqual(self.helper.recovery_confirm,before)

  def test_opening_partial_gap_returns_to_mpc_without_positive_acceleration(self):
    self.lead.dRel=10.;self.tick(80)
    initial=self.helper.cap
    for _ in range(15):
      before=self.helper.cap
      self.recovery_tick(desired=12.,planned=-.2,relative=1.)
      self.assertLessEqual(self.helper.cap,0.)
      self.assertLessEqual(self.helper.cap-before,1.2*.05+1e-8)
      self.assertFalse(self.helper.releasing)
    self.assertGreater(self.helper.cap,initial+.35*.75)

  def test_moderately_opening_gap_hands_back_before_full_reserve(self):
    self.lead.dRel=10.;self.tick(80)
    before=self.helper.cap
    for _ in range(12):
      self.recovery_tick(desired=30.,planned=-.2,relative=.6)
      self.assertLessEqual(self.helper.cap,0.)
      self.assertFalse(self.helper.releasing)
    self.assertGreater(self.helper.cap,before+.35*.6)
    self.assertGreater(self.helper.handover_confirm,.2)

  def test_partial_handover_requires_physical_room(self):
    self.tick(80)
    for _ in range(10):
      before=self.helper.cap
      self.recovery_tick(desired=12.,planned=.7,relative=1.)
      self.assertLessEqual(self.helper.cap-before,.35*.05+1e-8)
      self.assertEqual(self.helper.handover_confirm,0.)

  def test_closing_again_cancels_partial_handover(self):
    self.lead.dRel=10.;self.tick(80)
    for _ in range(8):self.recovery_tick(desired=12.,planned=-.2,relative=1.)
    self.assertGreater(self.helper.handover_confirm,0.)
    self.recovery_tick(desired=12.,planned=-1.,relative=-1.)
    self.assertEqual(self.helper.handover_confirm,0.)
    self.assertFalse(self.helper.releasing)


if __name__ == '__main__':
  unittest.main()


class TestDistantLeadApproach(unittest.TestCase):
  def setUp(self):
    from openpilot.selfdrive.controls.lib.lead_gap_reserve import DistantLeadApproach
    self.h = DistantLeadApproach()
    self.lead = SimpleNamespace(present=True, radar=True, radarTrackId=57, modelProb=.72,
                                dRel=79., vRel=-10., vLead=-.05, aLeadK=0., dPath=.1)
    self.t = 1.

  def tick(self, count=1, **kwargs):
    args = dict(speed=10., planned=-.05, previous=-.05, dt=.05, near=-.3, far=-.5, enabled=True, acceleration=0.)
    args.update(kwargs)
    for _ in range(count):
      self.lead.dRel += self.lead.vRel*.05
      self.t += .05
      result = self.h.update(self.lead, stamp=self.t, now=self.t, **args)
    return result

  def test_stationary_queue_requires_history_and_preview(self):
    self.assertIsNone(self.tick(10))
    cap = self.tick(3)
    self.assertAlmostEqual(cap, -.065)
    self.assertEqual(self.h.update(self.lead, 10., -.05, cap, .05, -.3, -.5, self.t, self.t, True, acceleration=0.), cap)
    self.assertIsNone(self.h.update(self.lead, 10., 0., cap, .05, 0., 0., self.t, self.t, True, acceleration=0.))
    self.assertIsNone(self.h.update(self.lead, 10., 0., cap, .05, -.3, -.5, self.t, self.t, True, acceleration=0.))
    for args in (dict(near=-.05), dict(far=-.2), dict(far=-.35, near=-.4),
                 dict(planned=-1.), dict(far=float('nan')), dict(planned=.3)):
      self.assertIsNone(self.tick(**args))
    self.assertIsNone(self.tick(enabled=False))
    self.assertIsNone(self.tick())

  def test_target_change_stale_radar_and_close_lead(self):
    self.assertIsNotNone(self.tick(14))
    self.lead.radarTrackId += 1
    self.assertIsNone(self.tick())
    self.assertIsNotNone(self.tick(12))
    self.assertIsNone(self.h.update(self.lead, 10., 0., 0., .05, -.3, -.5, self.t, self.t+.2, True, acceleration=0.))
    self.assertIsNone(self.tick())
    for key, value in [('dRel', 30.), ('radar', False), ('dPath', 1.), ('modelProb', .6),
                       ('vRel', -5.), ('vLead', 2.), ('aLeadK', 1.)]:
      self.setUp()
      setattr(self.lead, key, value)
      self.assertIsNone(self.tick(15))

  def test_ramp_handoff_and_stronger_brake_priority(self):
    self.tick(12)
    previous = 0.
    for _ in range(20):
      cap = self.tick(previous=previous, planned=0., near=-.6, far=-.8)
      self.assertGreaterEqual(cap, previous-.015001)
      self.assertGreaterEqual(cap, -.12)
      self.assertEqual(apply_lead_gap_cap(-1.2, 8., -.2, cap, 10., .5, previous, .05), (-1.2, 8., -.2))
      previous = cap
    self.assertIsNone(self.tick(planned=-.25))
    self.assertIsNone(self.tick(planned=-.8))


  def test_loaded_brake_and_invalid_measurement(self):
    self.assertIsNotNone(self.tick(15))
    self.assertIsNone(self.tick(acceleration=-.3))
    self.assertIsNone(self.tick(acceleration=float('nan')))
    self.assertIsNone(self.tick())

  def test_confirmed_lead_tapers_into_forecast_without_weakening_protection(self):
    self.lead.modelProb = .99
    self.tick(15)
    cap = self.tick(planned=-.5, previous=-.5, near=-.65, far=-.85, acceleration=-.4)
    self.assertAlmostEqual(cap, -.5225)
    self.assertEqual(apply_lead_gap_cap(-1.4, 7., -.3, cap, 10., .5, -.5, .05), (-1.4, 7., -.3))
    self.assertIsNone(self.tick(planned=-.55, previous=cap, near=-.35, far=-.5))
    self.assertIsNone(self.tick(planned=-.5, previous=cap, near=-.65, far=-.85, acceleration=-.9))

  def test_moving_lead_with_little_closure_needs_no_added_brake(self):
    self.lead.vLead, self.lead.vRel, self.lead.modelProb = 7., -3., .99
    self.assertIsNone(self.tick(16))


class TestRegenApproach(unittest.TestCase):
  def setUp(self):
    self.helper = LeadGapReserve()
    self.lead = SimpleNamespace(present=True, radar=True, radarTrackId=12, modelProb=.99,
                                dRel=25., vRel=-1.5, vLead=12.5, aLeadK=-.7, dPath=.1)
    self.time = 0.
    for _ in range(14):
      self.observe()

  def observe(self, enabled=True, age=0.):
    self.time += .05
    self.lead.dRel += self.lead.vRel*.05
    self.helper.update(self.lead, 14., 1.1, 3., self.time, self.time+age, enabled)

  def cap(self, previous=-.25, planned=-.25, near=-.8, far=-1., speed=14., dt=.05):
    return self.helper.regen_approach_cap(self.lead, speed, planned, previous, dt, near, far)

  def test_preview_ramps_and_does_not_repeat_on_duplicate_radar(self):
    a = self.cap()
    self.assertAlmostEqual(a, -.28)
    self.assertEqual(self.cap(previous=a), a)
    self.assertAlmostEqual(self.cap(previous=-.23), -.26)
    self.assertAlmostEqual(self.cap(previous=-.26), -.26)
    for _ in range(10):
      self.observe()
      new = self.cap(previous=a)
      self.assertGreaterEqual(new, a-.030001)
      a = new
    self.assertAlmostEqual(a, -.45)
    self.assertEqual(apply_lead_gap_cap(-1.7, 13., -.5, a, 14., .2, -.5, .05), (-1.7, 13., -.5))

  def test_limit_and_preview_must_agree(self):
    for args in (dict(near=-.1), dict(far=.1), dict(near=float('nan')), dict(far=float('inf')),
                 dict(previous=float('nan')), dict(dt=0.), dict(planned=-.9), dict(planned=.15),
                 dict(planned=-.6, near=-.7), dict(speed=4.5)):
      with self.subTest(args=args):
        self.assertIsNone(self.cap(**args))
    self.assertIsNone(self.helper.regen_floor)
    self.assertAlmostEqual(self.cap(previous=-.79, planned=-.71, near=-1.5, far=-1.6), -.8)

  def test_requires_current_confirmed_moving_radar_lead(self):
    for name, value in (('radar', False), ('radarTrackId', 7), ('modelProb', .8), ('dPath', 1.4),
                        ('vRel', .1), ('vRel', -6.), ('aLeadK', .2), ('vLead', 0.), ('dRel', 60.)):
      with self.subTest(name=name):
        original = getattr(self.lead, name)
        setattr(self.lead, name, value)
        self.assertIsNone(self.cap())
        setattr(self.lead, name, original)
    self.lead.radarTrackId = 7
    self.observe()
    self.assertIsNone(self.cap())

  def test_stale_or_disabled_resets_confirmation(self):
    for args in (dict(age=.21), dict(enabled=False)):
      self.assertIsNotNone(self.cap())
      self.observe(**args)
      self.assertIsNone(self.cap())
      for _ in range(14):
        self.observe()


class TestNormalStopGap(unittest.TestCase):
  def setUp(self):
    from openpilot.selfdrive.controls.lib.lead_gap_reserve import NormalStopGap
    self.h=NormalStopGap()
    self.lead=SimpleNamespace(present=True,radar=True,radarTrackId=7,modelProb=.99,dPath=0.,dRel=15.,vRel=-5.,vLead=0.)
  def tick(self,speed=5.,enabled=True):
    t=0. if self.h.stamp is None else self.h.stamp+.05
    self.lead.vRel=self.lead.vLead-speed
    return self.h.update(self.lead,speed,-.5,t,t,enabled)
  def test_close_stationary_handoff_builds_only_after_confirmation(self):
    self.lead.aLeadK = 0.
    self.lead.dRel = 10.
    def extra(previous=-1.2, planned=-1., age=0.):
      return self.h.rolling_brake(self.lead, self.lead, 4., -.8, planned, previous, .05, self.h.stamp+age)
    for i in range(11):
      self.lead.dRel -= .2
      self.tick(speed=4.)
      if i <= 4:
        self.assertAlmostEqual(extra(), 0.)
    self.assertAlmostEqual(extra(), .22)
    self.assertAlmostEqual(extra(previous=-1.), .06)
    self.assertEqual(extra(planned=-2.), 0.)
    self.assertEqual(extra(age=.15), 0.)
    for field, bad in (('dPath', .6), ('modelProb', .91), ('dRel', 13.), ('vLead', .35)):
      old = getattr(self.lead, field)
      setattr(self.lead, field, bad)
      self.assertEqual(extra(), 0.)
      setattr(self.lead, field, old)
    self.lead.radarTrackId += 1
    self.tick(speed=4.)
    self.assertEqual(extra(), 0.)

  def test_rolling_queue_anticipates_stop_without_weakening_braking(self):
    self.lead.vLead, self.lead.aLeadK = 1., 0.
    self.lead.dRel = 21.
    def extra(previous=-2.08, planned=-1.9, other=None, age=0.):
      return self.h.rolling_brake(self.lead, other or self.lead, 7., -1.9, planned, previous, .05, self.h.stamp+age)
    for i in range(25):
      self.lead.dRel -= .3
      self.tick(speed=7.)
      if i < 20:
        self.assertEqual(extra(), 0.)
    self.assertAlmostEqual(extra(), .18)
    self.assertAlmostEqual(extra(previous=-1.9), .0175)
    self.assertEqual(extra(planned=-2.5), 0.)
    self.assertEqual(extra(age=.12), 0.)
    self.assertEqual(extra(other=SimpleNamespace(present=True, radar=True, radarTrackId=99)), 0.)
    for key, value in (('aLeadK', .2), ('modelProb', .8), ('radarTrackId', 8), ('dRel', 28.),
                       ('vLead', .5), ('dPath', .9), ('vRel', float('nan'))):
      original = getattr(self.lead, key)
      setattr(self.lead, key, value)
      self.assertEqual(extra(), 0., key)
      setattr(self.lead, key, original)

  def test_settling_lead_holds_only_surplus_gap_braking(self):
    from copy import deepcopy
    self.lead.vLead = 1.
    self.lead.dRel = 7.85
    for _ in range(25):
      self.lead.dRel -= .1
      self.tick(speed=3.)
    self.lead.vLead, self.lead.vRel = 0., -2.8
    self.h.cap = -1.4
    def step(distance=5.2, accel=-1.3, planned=-1.15, other=None, age=0.):
      h = deepcopy(self.h)
      self.lead.dRel = distance
      t = h.stamp + .05
      return h.update(self.lead, 2.8, planned, t, t+age, True, other, acceleration=accel)
    self.assertAlmostEqual(step(), -1.4)
    self.lead.vRel = -3.
    self.assertAlmostEqual(step(), -1.44)
    self.lead.vRel = -2.8
    self.assertAlmostEqual(step(distance=4.75), -1.44)
    self.assertAlmostEqual(step(accel=-.9), -1.44)
    self.assertAlmostEqual(step(planned=-1.6), -1.44)
    self.assertAlmostEqual(step(age=.15), -1.44)
    self.assertAlmostEqual(step(other=SimpleNamespace(present=True, radar=False)), -1.44)
    self.lead.modelProb = .91
    self.assertAlmostEqual(step(), -1.44)

  def test_close_slowdown_uses_confirmed_radar_and_matching_light_only(self):
    self.lead.vLead, self.lead.aLeadK = 3., -1.
    self.lead.dRel = 8.2
    for i in range(25):
      self.lead.dRel -= .05
      self.tick(speed=4.)
    now = self.h.stamp
    light = SimpleNamespace(braking=True, radarTrackId=7, frameMonoTime=round(now*1e9), distance=6.95)
    def extra(obs=None, previous=-.8, planned=-.6, age=0.):
      return self.h.rolling_brake(self.lead, self.lead, 4., -.5, planned, previous, .05, now+age, observation=obs)
    self.assertAlmostEqual(extra(), .12)
    self.assertAlmostEqual(extra(light), .15)
    self.assertAlmostEqual(extra(light, previous=-.6), .0325)
    self.assertEqual(extra(light, planned=-1.7), 0.)
    self.assertEqual(extra(light, planned=.1), 0.)
    self.assertEqual(extra(light, age=.2), 0.)
    for field, value in (('radarTrackId', 8), ('frameMonoTime', 0), ('braking', False), ('distance', 10.)):
      observation = SimpleNamespace(**{**vars(light), field: value})
      self.assertAlmostEqual(extra(observation), .12)
    for field, value in (('present', False), ('radar', False), ('vRel', 0.), ('aLeadK', 0.),
                         ('aLeadK', -.5), ('dRel', 10.), ('modelProb', .7), ('dPath', .75),
                         ('dRel', 3.), ('vLead', float('nan'))):
      original = getattr(self.lead, field)
      setattr(self.lead, field, value)
      self.assertEqual(extra(light), 0., field)
      setattr(self.lead, field, original)
    self.h.reset()
    self.assertEqual(extra(light), 0.)

  def test_normal_approach_arms_and_requests_braking(self):
    for _ in range(20):self.lead.dRel-=.25;cap=self.tick()
    self.assertTrue(self.h.armed);self.assertLess(cap,-.5)
  def test_late_stationary_approach_keeps_existing_brake_only_while_needed(self):
    for case in ('closing', 'opening', 'weak', 'different', 'more_room', 'gentle', 'disabled'):
      with self.subTest(case=case):
        self.setUp()
        self.lead.vLead = -.3
        for i in range(12):
          self.lead.dRel = 10.4 - .25*i
          self.lead.vRel = -5.8
          self.h.update(self.lead, 5.5, -2.85, i*.05, i*.05, True)
        self.assertTrue(self.h.armed)
        previous = self.h.cap
        self.lead.dRel -= .25
        other = None
        speed = 5.4
        if case == 'opening':
          self.lead.vLead = .4
        if case == 'weak':
          self.lead.modelProb = .92
        if case == 'different':
          other = SimpleNamespace(present=True, radar=True, radarTrackId=9)
        if case == 'more_room':
          speed = 4.
        self.lead.vRel = self.lead.vLead-speed
        planned = -1. if case == 'gentle' else -2.6
        cap = self.h.update(self.lead, speed, planned, .6, .6, case != 'disabled', other)
        if case == 'disabled':
          self.assertIsNone(cap)
        elif case == 'closing':
          self.assertAlmostEqual(cap, previous)
          self.assertEqual(apply_lead_gap_cap(-3.3, 0., 0., cap, speed, .5, previous, .05)[0], -3.3)
        else:
          self.assertGreater(cap, previous)

  def test_low_speed_only_does_not_force_more_gap(self):
    self.lead.dRel=2.
    for _ in range(20):self.assertIsNone(self.tick(speed=.5))
    self.assertFalse(self.h.stopping)
  def test_shorter_target_only_when_comfortable_and_confirmed(self):
    for distance, planned, expected in ((4., -.5, 2.5), (3.5, -.5, 2.), (3.2, -.5, 1.8),
                                        (3., -.5, 2.5), (3.2, -1.2, 2.)):
      with self.subTest(distance=distance, planned=planned):
        self.setUp()
        for _ in range(20):
          self.lead.dRel -= .25
          self.tick()
        self.assertTrue(self.h.armed)
        self.lead.dRel, self.lead.vRel = distance, -1.3
        self.h.distance, self.h.relative = distance + .065, -1.3
        stamp = self.h.stamp + .05
        self.h.update(self.lead, 1.3, planned, stamp, stamp, True)
        self.assertEqual(self.h.target_gap, expected)
        self.lead.vLead = 1.
        self.tick(speed=1.3)
        self.assertEqual(self.h.target_gap, 2.5)

  def test_existing_moderate_braking_can_use_two_or_one_point_eight_meter_target(self):
    for distance,expected in ((3.7,2.),(3.6,1.8)):
      self.setUp()
      for _ in range(20):
        self.lead.dRel-=.25
        self.tick()
      self.lead.dRel=distance;self.lead.vRel=-2.
      self.h.distance=distance+.1;self.h.relative=-2.
      stamp=self.h.stamp+.05
      self.h.update(self.lead,2.,-1.7,stamp,stamp,True)
      self.assertEqual(self.h.target_gap,expected)

  def test_shorter_target_never_weakens_original_mpc_braking(self):
    from openpilot.selfdrive.controls.lib.lead_gap_reserve import apply_lead_gap_cap
    result=apply_lead_gap_cap(-3.,0.,0.,-.8,.5,.2,-3.,.05)
    self.assertEqual(result[0],-3.)

  def test_disabled_clears(self):
    for _ in range(20):self.tick()
    self.assertIsNone(self.tick(enabled=False));self.assertFalse(self.h.armed)
  def test_new_close_track_does_not_inherit_arm(self):
    for _ in range(20):self.tick()
    self.lead.radarTrackId=8;self.lead.dRel=4.
    self.assertIsNone(self.tick(speed=1.));self.assertFalse(self.h.armed)
  def test_moving_lead_does_not_hold_stop(self):
    for _ in range(20):self.tick()
    self.lead.vLead=1.;self.assertIsNone(self.tick());self.assertFalse(self.h.stopping)

  def arm_stationary_approach(self):
    self.lead.dRel = 9.
    for _ in range(14):
      self.lead.dRel -= .16
      self.tick(speed=3.2)
    self.assertTrue(self.h.gap_locked)

  def test_late_queue_unwinds_only_extra_brake_with_confirmed_room(self):
    # A rolling lead settles after the normal gap-lock window has passed.
    self.lead.vLead = .9
    for _ in range(24):
      self.lead.dRel -= .25
      self.tick()
    self.assertTrue(self.h.armed)
    self.lead.dRel, self.lead.vLead, self.lead.aLeadK = 2.55, -.07, -.77
    self.lead.vRel = -1.24
    self.h.distance, self.h.relative, self.h.cap = 2.612, -1.24, -1.886
    stamp = self.h.stamp + .05
    cap = self.h.update(self.lead, 1.024, -.985, stamp, stamp, True, acceleration=-1.78)
    self.assertGreater(cap, -1.886+.075)
    self.assertLessEqual(cap, -1.886+.090001)
    self.assertEqual(self.h.update(self.lead, 1.024, -.985, stamp, stamp, True, acceleration=-1.78), cap)
    self.assertFalse(self.h.stopping)

  def test_late_queue_rejects_uncertain_or_insufficient_room(self):
    for case in ('closing', 'weak', 'braking', 'other', 'stale', 'no_accel', 'strong_plan'):
      with self.subTest(case=case):
        self.setUp()
        self.lead.dRel, self.lead.vLead, self.lead.aLeadK = 2.55, -.07, -.77
        self.lead.vRel = -1.24
        self.h.identity, self.h.confirm, self.h.stamp = 7, 1.5, 10.
        self.h.armed = True
        self.h.distance, self.h.relative, self.h.cap = 2.612, -1.24, -1.886
        if case == 'closing':
          self.lead.dRel = 2.35
        if case == 'weak':
          self.lead.modelProb = .94
        if case == 'braking':
          self.lead.aLeadK = -1.2
        other = SimpleNamespace(present=True, radar=True, radarTrackId=8) if case == 'other' else None
        cap = self.h.update(self.lead, 1.024, -2. if case == 'strong_plan' else -.985,
                            10.05, 10.18 if case == 'stale' else 10.05, True, other,
                            acceleration=None if case == 'no_accel' else -1.78)
        if case == 'strong_plan':
          self.assertAlmostEqual(cap, -1.886+.075)  # original short-gap release
          self.assertEqual(apply_lead_gap_cap(-2., 1., 0., cap, 1.024, .2, -1.886, .05)[0], -2.)
        else:
          self.assertLessEqual(cap, -1.886+.040001)

  def test_loaded_queue_tapers_only_extra_braking(self):
    self.arm_stationary_approach()
    self.lead.dRel = self.h.distance = 3.
    self.lead.vRel = self.h.relative = -.9
    self.lead.aLeadK = 0.
    self.h.cap = -1.4
    t = self.h.stamp + .05
    result = self.h.update(self.lead, .9, -.7, t, t, True, acceleration=-1.2)
    self.assertAlmostEqual(result, -1.325)
    self.assertLessEqual(result, -.7)

  def test_queue_taper_requires_brake_evidence_and_room(self):
    from copy import copy
    self.arm_stationary_approach()
    for obstacle, accel, distance, planned in (
      (False, -.6, 3., -.7), (False, float('nan'), 3., -.7), (True, -1.2, 3., -.7),
      (False, -1.2, 2.45, -.7), (False, -1.2, 3., -1.6)):
      h = copy(self.h)
      self.lead.dRel = h.distance = distance
      self.lead.vRel = h.relative = -.9
      self.lead.aLeadK = 0.
      h.cap = -1.4
      baseline = copy(h)
      other = SimpleNamespace(present=True, radar=True, radarTrackId=42) if obstacle else None
      t = h.stamp + .05
      args = (self.lead, .9, planned, t, t, True, other)
      self.assertEqual(h.update(*args, acceleration=accel), baseline.update(*args))

  def test_cf_bus_return_handoff_keeps_gap_and_braking(self):
    self.arm_stationary_approach()
    for speed, distance in ((2.8, 6.3), (2.4, 5.55), (2.3, 5.4)):
      self.lead.dRel = distance
      self.tick(speed=speed)
    second = SimpleNamespace(**vars(self.lead))
    second.dRel, second.vRel, second.vLead = 5.15, -2.4, -.12
    self.lead.radarTrackId, self.lead.vRel, self.lead.vLead = 0, -2.6, -.32
    for _ in range(2):
      stamp = self.h.stamp+.05
      cap = self.h.update(self.lead, 2.23, -1.12, stamp, stamp, True, other=second)
      self.assertIsNotNone(cap)
      self.assertEqual(self.h.identity, 7)
      self.assertEqual(self.h.target_gap, 2.5)
    self.lead = second
    self.lead.dRel = 5.05
    self.assertIsNotNone(self.tick(speed=2.1))
    self.assertTrue(self.h.armed)

  def test_unrelated_secondary_cannot_bridge_track_change(self):
    for fields in (dict(dPath=.6), dict(dRel=6.9), dict(vLead=1.), dict(radar=False),
                   dict(modelProb=.7), dict(radarTrackId=99), dict(dRel=5.)):
      self.arm_stationary_approach()
      other = SimpleNamespace(**vars(self.lead))
      other.vRel = -2.4
      vars(other).update(fields)
      self.lead.radarTrackId, self.lead.vRel = 0, -2.4
      stamp = self.h.stamp+.05
      self.assertIsNone(self.h.update(self.lead, 2.4, -1., stamp, stamp, True, other=other))
      self.assertFalse(self.h.armed)
      self.setUp()

  def test_fading_confidence_can_finish_but_not_start_or_transfer_a_stop(self):
    self.arm_stationary_approach()
    for d in (6., 5.4, 4.8, 4.2, 3.6, 3.1):
      self.lead.dRel = d
      self.tick(speed=2.)
    self.lead.modelProb = .78
    self.lead.dRel = 2.6
    self.assertIsNotNone(self.tick(speed=.22))
    self.assertTrue(self.h.stopping)
    self.assertEqual(self.h.target_gap, 2.5)
    self.lead.radarTrackId += 1
    self.assertIsNone(self.tick(speed=.2))
    self.assertFalse(self.h.stopping)
    self.assertFalse(self.h.armed)

  def test_locked_stop_releases_on_motion_override_or_stale_radar(self):
    for reason in ('motion', 'override', 'stale'):
      self.setUp()
      self.arm_stationary_approach()
      if reason == 'motion':
        self.lead.vLead = 1.
        self.assertIsNone(self.tick(speed=2.))
      elif reason == 'override':
        self.assertIsNone(self.tick(enabled=False))
      else:
        t = self.h.stamp
        self.assertIsNone(self.h.update(self.lead, 3.2, -.5, t, t+.21, True))
      self.assertFalse(self.h.gap_locked)
      self.assertFalse(self.h.stopping)

  def observe_queue(self, count, steering=True):
    for _ in range(count):
      self.lead.dRel -= .14
      self.lead.vRel = -2.8
      stamp = 0. if self.h.stamp is None else self.h.stamp+.05
      cap = self.h.update(self.lead, 2.8, -.6, stamp, stamp, True, steering_pressed=steering)
      if steering:
        self.assertIsNone(cap)
        self.assertFalse(self.h.armed or self.h.stopping)
    return cap

  def test_d8_queue_observation_survives_steering_without_commanding_brakes(self):
    self.lead.dRel = 10.
    self.observe_queue(13)
    cap = self.observe_queue(1, steering=False)
    self.assertTrue(self.h.gap_locked)
    self.assertAlmostEqual(cap, -.6-1.25*.05)
    self.observe_queue(4)
    self.assertIsNotNone(self.observe_queue(1, steering=False))
    self.assertEqual(self.h.target_gap, 2.5)

  def test_queue_reconfirmation_after_invalid_observation(self):
    for reason in ('moving', 'side', 'confidence', 'id', 'jump', 'other', 'disabled', 'stale'):
      with self.subTest(reason=reason):
        self.setUp()
        self.lead.dRel = 10.
        self.observe_queue(12)
        sample = SimpleNamespace(**vars(self.lead))
        other = None
        if reason == 'moving': sample.vLead = .6
        if reason == 'side': sample.dPath = .9
        if reason == 'confidence': sample.modelProb = .9
        if reason == 'id': sample.radarTrackId += 1
        if reason == 'jump': sample.dRel += .6
        if reason == 'other': other = SimpleNamespace(present=True, radar=True, radarTrackId=99)
        stamp = self.h.stamp+.05
        now = stamp + (.25 if reason == 'stale' else 0.)
        self.assertIsNone(self.h.update(sample, 2.8, -.6, stamp, now, reason != 'disabled', other, steering_pressed=True))
        self.assertIsNone(self.observe_queue(1, steering=False))

  def test_queue_repeated_frames_do_not_arm_or_reuse_braking(self):
    self.lead.dRel = 10.
    self.observe_queue(1)
    for _ in range(30):
      self.assertIsNone(self.h.update(self.lead, 2.8, -.6, 0., 0., True, steering_pressed=True))
    self.assertIsNone(self.observe_queue(1, steering=False))
    self.observe_queue(12)
    self.assertIsNotNone(self.observe_queue(1, steering=False))
    self.assertIsNone(self.h.update(self.lead, 2.8, -.6, self.h.stamp, self.h.stamp, True, steering_pressed=True))
