import math
import unittest

from openpilot.selfdrive.kisapilot.bump_approach import BumpApproach


class TestBumpApproach(unittest.TestCase):
  @staticmethod
  def cap(profile, now, distance, target=30., speed=60., channel='main'):
    return profile.update(now, distance, target, speed, 1.5, 1.5, .8, channel)

  def test_braking_strength_increases_as_the_crossing_gets_closer(self):
    h = BumpApproach()
    distances = list(range(145, 24, -1))
    caps = [self.cap(h, 100.+i*.07, d) for i, d in enumerate(distances)]
    self.assertEqual(caps[0], 250.)
    self.assertEqual(caps[-1], 30.)
    active = [(d, v/3.6) for d, v in zip(distances, caps) if 30. < v < 250.]
    self.assertGreater(len(active), 90)
    self.assertGreater(active[0][1]*3.6, 59.)
    decel = [(a[1]**2-b[1]**2)/(2.*(a[0]-b[0])) for a, b in zip(active, active[1:])]
    self.assertTrue(all(a < b for a, b in zip(decel, decel[1:])))
    self.assertLess(decel[0], .6)
    self.assertGreater(decel[-1], 1.4)

  def test_falling_speed_and_distance_jitter_do_not_release_an_active_profile(self):
    h = BumpApproach()
    first = self.cap(h, 100., 100.)
    self.assertGreater(first, 30.)
    second = self.cap(h, 100.1, 98., speed=55.)
    self.assertLess(second, first)
    self.assertEqual(self.cap(h, 100.2, 101., speed=48.), second)

  def test_late_detection_and_final_margin_keep_the_crossing_target(self):
    for target in (20., 30., 35., 40.):
      for distance in (0., 12.):
        self.assertEqual(self.cap(BumpApproach(), 100., distance, target), target)

  def test_new_bump_and_gap_reset_profile(self):
    h = BumpApproach()
    self.cap(h, 100., 10.)
    self.assertEqual(self.cap(h, 100.1, 180.), 250.)
    self.cap(h, 100.2, 10.)
    self.assertEqual(self.cap(h, 102., 180.), 250.)

  def test_channels_do_not_share_state(self):
    h = BumpApproach()
    self.cap(h, 100., 10.)
    self.assertEqual(self.cap(h, 100., 180., channel='plus'), 250.)

  def test_invalid_data_clears_the_profile(self):
    h = BumpApproach()
    self.cap(h, 100., 10.)
    self.assertEqual(self.cap(h, 100.1, math.nan), 250.)
    self.assertNotIn('main', h.states)

  def test_mid_approach_admission_does_not_jump_to_crossing_speed(self):
    for speed, distance in ((40., 45.), (50., 65.), (60., 100.), (70., 150.)):
      h = BumpApproach()
      with self.subTest(speed=speed, distance=distance):
        first = self.cap(h, 100., distance, speed=speed)
        self.assertAlmostEqual(first, speed)
        second = self.cap(h, 100.1, distance-1., speed=speed)
        self.assertTrue(30. < second < first)

  def test_current_speed_below_cruise_setting_starts_ahead_of_crossing(self):
    h = BumpApproach()
    cap = h.update(100., 75., 30., 43., 1.5, 1.5, .8, 'main', cruise_speed=50.)
    self.assertTrue(30. < cap < 50.)

  def test_unavoidably_late_report_keeps_full_request(self):
    self.assertEqual(self.cap(BumpApproach(), 100., 24., speed=50.), 30.)
