import unittest
from copy import deepcopy
from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.congestion_follow import CongestionFollow


class TestCongestionFollow(unittest.TestCase):
  def setUp(self):
    self.helper = CongestionFollow()
    self.lead = SimpleNamespace(present=True, radar=True, radarTrackId=4, modelProb=.99, dRel=12., dPath=0., vLead=0.)

  def tick(self, speed, seconds, enabled=True, normal=1.6, highway=False):
    self.lead.vLead = speed
    result = None
    for _ in range(round(seconds/.05)):
      result = self.helper.update(self.lead, speed, normal, .9, enabled, .05, highway=highway)
    return result

  def arm(self):
    self.tick(0., 3.)
    self.tick(3., 4.)
    self.tick(0., 4.)

  def test_single_stop_keeps_normal_departure(self):
    self.tick(0., 8.)
    self.assertEqual(self.tick(3., 5.), (.9, 1.6))

  def test_repeated_waves_add_moving_reserve_and_limit_accel(self):
    self.arm()
    follow, accel = self.tick(3., 2.)
    self.assertAlmostEqual(follow, 1.15)
    self.assertGreaterEqual(accel, .75)
    self.assertLessEqual(accel, 1.1)

  def test_standstill_clearance_unchanged(self):
    self.arm()
    self.assertEqual(self.tick(0., 1.)[0], .9)

  def test_existing_lower_acceleration_limit_preserved(self):
    self.arm()
    self.assertEqual(self.tick(3., 2., normal=.3)[1], .3)
    self.assertEqual(self.tick(3., 2., normal=-.5)[1], -.5)

  def test_driver_override_clears_context(self):
    self.arm()
    self.assertEqual(self.tick(3., .05, enabled=False), (.9, 1.6))
    self.assertEqual(len(self.helper.stops), 0)

  def test_sustained_flow_clears_context(self):
    self.arm()
    self.assertEqual(self.tick(11., 15.), (.9, 1.6))
    self.assertEqual(self.tick(3., 2.), (.9, 1.6))

  def test_persistent_lead_loss_releases_acceleration_cap(self):
    self.arm()
    self.lead.present = False
    self.assertEqual(self.tick(3., 4.), (.9, 1.6))
    self.assertFalse(self.helper.stops)

  def test_cut_in_requires_confirmation(self):
    self.arm()
    self.lead.radarTrackId = 8
    follow, accel = self.tick(3., .5)
    self.assertEqual(follow, .9)
    self.assertLess(accel, 1.6)
    self.assertEqual(self.helper.requested_accel_limit, 1.6)

  def test_invalid_lead_rejected(self):
    self.arm()
    self.lead.dRel = float('nan')
    follow, accel = self.tick(3., 1.)
    self.assertEqual(follow, .9)
    self.assertLess(accel, 1.6)
    self.assertEqual(self.helper.requested_accel_limit, 1.6)

  def test_highway_creeping_waves_use_gentler_acceleration(self):
    self.tick(1.6, 3., highway=True)
    self.tick(3.5, 4., highway=True)
    self.tick(1.6, 4., highway=True)
    follow, accel = self.tick(3., 2., highway=True)
    self.assertAlmostEqual(follow, 1.15)
    self.assertAlmostEqual(accel, .5+.25*3./8.)

  def test_confirmed_highway_restart_releases_only_the_acceleration_cap(self):
    self.tick(0., 3., highway=True)
    self.tick(3.5, 4., highway=True)
    follow, previous = self.tick(0., 4., highway=True)
    self.assertAlmostEqual(previous, .5)

    self.lead.vLead = 2.
    for _ in range(20):
      t_follow, current = self.helper.update(self.lead, 0., 1.6, .9, True, .05, highway=True, restart_opening=True)
      self.assertEqual(t_follow, follow)
      self.assertGreaterEqual(current, previous)
      self.assertLessEqual(current-previous, .0275+1e-9)
      previous = current
    self.assertAlmostEqual(current, 1.0)
    self.assertAlmostEqual(self.helper.requested_accel_limit, .5)
    for normal, expected in ((.7, .7), (-.5, -.5)):
      self.assertAlmostEqual(self.helper.update(self.lead, 0., normal, .9, True, .05, highway=True, restart_opening=True)[1], expected)
    self.assertAlmostEqual(self.helper.update(self.lead, 0., 1.6, .9, True, .05, highway=True)[1], .5)

  def test_restart_headroom_needs_a_trusted_lead_and_highway_queue(self):
    for highway in (True, False):
      self.setUp()
      self.tick(0., 3., highway=highway)
      self.tick(3.5, 4., highway=highway)
      self.tick(0., 4., highway=highway)
      self.lead.radarTrackId += 1
      baseline = deepcopy(self.helper)
      for _ in range(1 if highway else 20):
        observed = self.helper.update(self.lead, 0., 1.6, .9, True, .05, highway=highway, restart_opening=True)
        expected = baseline.update(self.lead, 0., 1.6, .9, True, .05, highway=highway)
        self.assertEqual(observed, expected)

  def test_highway_accel_limit_releases_gradually_after_signal_loss(self):
    for lost_lead, lost_highway in ((True, False), (False, True), (True, True)):
      with self.subTest(lost_lead=lost_lead, lost_highway=lost_highway):
        self.setUp()
        self.tick(1.6, 3., highway=True)
        self.tick(3.5, 4., highway=True)
        self.tick(1.6, 4., highway=True)
        _, before = self.tick(3., 2., highway=True)
        self.lead.present = not lost_lead
        follow, after = self.tick(3., .05, highway=not lost_highway)
        self.assertAlmostEqual(follow, .9 if lost_lead else 1.15)
        self.assertAlmostEqual(self.helper.requested_accel_limit, 1.6 if lost_lead else .88125)
        self.assertLessEqual(after - before, .015 + 1e-9)
        self.lead.present = True
        for _ in range(56):
          _, restored = self.tick(3., .05, highway=True)
          self.assertLessEqual(restored - after, .015 + 1e-9)
          after = restored
        self.assertAlmostEqual(restored, before)

  def test_upper_limit_never_overrides_braking_or_driver_input(self):
    self.arm()
    self.lead.present = False
    self.assertEqual(self.tick(0., .05, normal=-1.5), (.9, -1.5))
    self.assertEqual(self.tick(0., .05, enabled=False), (.9, 1.6))

  def test_highway_single_wave_does_not_limit_departure(self):
    self.tick(1.6, 8., highway=True)
    self.assertEqual(self.tick(3.5, 4., highway=True), (.9, 1.6))

  def test_highway_creep_threshold_noise_is_not_a_second_wave(self):
    self.tick(1.6, 3., highway=True)
    for _ in range(5):
      self.tick(2.5, 3., highway=True)
      self.tick(1.6, 3., highway=True)
    self.assertEqual(len(self.helper.stops), 1)
    self.assertEqual(self.helper.strength, 0.)

  def test_highway_keeps_stronger_deceleration_and_driver_override(self):
    self.tick(1.6, 3., highway=True)
    self.tick(3.5, 4., highway=True)
    self.tick(1.6, 4., highway=True)
    self.assertEqual(self.tick(3., 1., normal=-1.5, highway=True)[1], -1.5)
    self.assertEqual(self.tick(3., .05, enabled=False, highway=True), (.9, 1.6))

  def test_non_highway_creeping_does_not_arm_new_threshold(self):
    self.tick(1.6, 3.)
    self.tick(3.5, 4.)
    self.tick(1.6, 4.)
    self.assertEqual(self.tick(3., 2.), (.9, 1.6))

  def test_continuous_stop_is_one_event(self):
    self.tick(0., 80.)
    self.assertEqual(len(self.helper.stops), 1)
    self.assertEqual(self.helper.strength, 0.)


class TestHighwayQueueGate(unittest.TestCase):
  def test_only_current_valid_highway_navigation_enables_highway_queue(self):
    import ast
    from pathlib import Path
    tree = ast.parse((Path(__file__).parents[1]/'lib/longitudinal_planner.py').read_text(encoding='utf8'))
    expression = next(k.value for n in ast.walk(tree) if isinstance(n, ast.Call)
                      for k in n.keywords if k.arg == 'highway_queue')
    code = compile(ast.Expression(body=expression), 'actual_highway_queue_gate', 'eval')

    class SM(dict):
      checks = True
      logMonoTime = {'kisaNavigation': int(10e9)}
      def all_checks(self, services):
        return self.checks

    sm = SM(kisaNavigation=SimpleNamespace(naviHighway=True))
    self.assertTrue(eval(code, dict(sm=sm, now=10.5)))
    for now in (9.9, 11.01):
      self.assertFalse(eval(code, dict(sm=sm, now=now)))
    sm.checks = False
    self.assertFalse(eval(code, dict(sm=sm, now=10.5)))
    sm.checks = True
    sm['kisaNavigation'].naviHighway = False
    self.assertFalse(eval(code, dict(sm=sm, now=10.5)))


  def test_highway_restart_needs_confirmed_opening_and_extra_standstill_room(self):
    import ast
    from pathlib import Path

    root = Path(__file__).parents[1]/'lib'
    def keyword(path, name):
      tree = ast.parse(path.read_text(encoding='utf8'))
      node = next(k.value for n in ast.walk(tree) if isinstance(n, ast.Call)
                  for k in n.keywords if k.arg == name)
      return compile(ast.Expression(body=node), name, 'eval')

    lead = SimpleNamespace(vRel=.7, dRel=5.)
    radar = SimpleNamespace(leadOne=lead)
    planner = SimpleNamespace(launch_follow=SimpleNamespace(opening=True), fcw=False)
    env = dict(self=planner, v_ego=2., sm=dict(radarState=radar))
    launch_gate = keyword(root/'longitudinal_planner.py', 'highway_restart_opening')
    self.assertTrue(eval(launch_gate, env))
    for obj, key, value in ((lead, 'vRel', .3), (planner, 'fcw', True), (planner.launch_follow, 'opening', False)):
      previous = getattr(obj, key)
      setattr(obj, key, value)
      self.assertFalse(eval(launch_gate, env))
      setattr(obj, key, previous)

    mpc_gate = keyword(root/'longitudinal_mpc_lib/long_mpc.py', 'restart_opening')
    env = dict(highway_restart_opening=True, reset_state=False, radarstate=radar, stop_distance=3.)
    self.assertTrue(eval(mpc_gate, env))
    env['stop_distance'] = 4.
    self.assertFalse(eval(mpc_gate, env))
    env.update(stop_distance=3., reset_state=True)
    self.assertFalse(eval(mpc_gate, env))


if __name__ == '__main__':
  unittest.main()
