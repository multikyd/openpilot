import unittest
from unittest.mock import patch

from openpilot.selfdrive.kisapilot.bump_learning import BumpMemory, offset


class TestBumpOverrideReview(unittest.TestCase):
  def setUp(self):
    self.memory = BumpMemory()
    self.record = self.memory._record(37., 127., 0., True)

  def passage(self, stamp, **kwargs):
    args = dict(record=self.record, peak=1., above=0, samples=100, speed=39.,
                manual=True, eligible=False, now=stamp,
                override_seconds=.8, override_eligible=True, front=dict(sharp=False, smooth=True))
    args.update(kwargs)
    with patch('openpilot.selfdrive.kisapilot.bump_learning.time.time', return_value=stamp):
      self.memory.finish_pass(**args)

  def test_incomplete_or_abrupt_entry_cannot_raise_target(self):
    for profile in (None, dict(sharp=False, smooth=False)):
      self.passage(1000.)
      self.passage(1400., front=profile)
      self.assertEqual(self.record['target'], 30)
      self.assertNotIn('override_passes', self.record)

  def test_two_independent_passes_apply_to_this_site(self):
    self.passage(1000.)
    self.assertNotIn('override_adjustment', self.record)
    self.passage(1400.)
    self.assertEqual(self.record['override_adjustment']['speed'], 35)
    self.assertEqual(self.record['target'], 35)
    self.assertIn('적용', self.memory.notice)
    self.assertEqual(self.memory.override_events[-1]['passes'], 2)

  def test_repeated_faster_passes_are_capped_at_40(self):
    self.passage(1000., speed=45., road_limit=50.)
    self.assertEqual(self.record['target'], 30)
    self.passage(1400., speed=45., road_limit=50.)
    self.assertEqual(self.record['target'], 40)

  def test_repeated_40_passes_propose_40(self):
    for stamp in (1000., 1400.):
      self.passage(stamp, speed=40.)
    self.assertEqual(self.record['override_adjustment']['speed'], 40)
    self.assertEqual(self.record['target'], 40)

  def test_later_faster_passes_raise_previous_35_target_to_40(self):
    for stamp in (1000., 1100.):
      self.passage(stamp, speed=36.)
    self.assertEqual(self.record['target'],35.)
    for stamp in (1300., 1400.):
      self.passage(stamp, speed=40.)
    self.assertEqual(self.record['target'],40.)

  def test_above_road_limit_crossing_does_not_learn(self):
    for index in range(115):
      now = 100.+index*.05
      distance = 30.-(now-100.)*40./3.6
      lat, lon = offset(37.,127.,0.,-distance)
      self.memory.gps(now,lat,lon,0.,1.)
      self.memory.sensor_last = now
      self.memory.samples.append((now,1.))
      self.memory.tick(now,40.,distance if distance>0 else None,manual=True,gas_pressed=True,
                       override_eligible=True,road_limit=35.)
    self.assertFalse(self.record.get('override_passes'))
    self.assertEqual(self.record['target'],30.)

  def test_same_encounter_and_brief_pedal_do_not_count(self):
    self.passage(1000.)
    self.passage(1010.)
    self.passage(1020., override_seconds=.1)
    self.assertEqual(len(self.record['override_passes']), 1)

  def test_excluded_context_and_missing_imu_do_not_count(self):
    self.passage(1000., override_eligible=False)
    self.passage(1400., samples=5)
    self.assertNotIn('override_passes', self.record)

  def test_rough_impact_clears_candidate_and_preserves_slowdown(self):
    for stamp in (1000., 1400.):
      self.passage(stamp)
    self.passage(2200., peak=4., above=3)
    self.assertNotIn('override_passes', self.record)
    self.assertLess(self.record['target'], 35)

  def test_inconsistent_speeds_do_not_propose(self):
    for stamp, speed in ((1000., 35.), (1400., 42.), (1800., 35.)):
      self.passage(stamp, speed=speed)
    self.assertNotIn('override_adjustment', self.record)

  def test_two_accelerator_passes_recover_a_saved_brake_cap_in_one_direction(self):
    self.passage(700., speed=23., brake_override=True, override_seconds=0.)
    self.assertEqual(self.record['manual_cap'], 23)
    self.memory = BumpMemory(self.memory.export())
    self.record = self.memory.records[0]
    other = self.memory._record(37., 127., 180., True)
    self.passage(1000., speed=28.)
    self.assertEqual(self.record['target'], 23)
    self.passage(1400., speed=28.)
    self.assertEqual((self.record['target'], self.record['manual_cap']), (28, 28))
    self.assertEqual(other['target'], 30)
    self.assertNotIn('override_passes', other)

  def test_history_survives_restart_but_expires(self):
    self.passage(1000.)
    self.memory = BumpMemory(self.memory.export())
    self.record = self.memory.records[0]
    self.passage(1400.)
    self.assertEqual(self.record['target'], 35)
    self.assertNotIn('override_passes', self.record)
    self.passage(1800., speed=40.)
    self.passage(1800.+91*86400, speed=40.)
    self.assertEqual(len(self.record['override_passes']), 1)
    self.assertEqual(self.record['target'], 35)

  def test_a_rough_pass_without_gas_breaks_the_pedal_pair(self):
    self.passage(1000.)
    self.passage(1100., peak=2., override_seconds=0.)
    self.passage(1200.)
    self.assertEqual(self.record['target'], 30)

  def test_previous_braking_does_not_block_a_new_approach(self):
    self.memory.tick(90., 35., manual=True, brake_pressed=True)
    self.simulate_approach()

  def test_only_accelerating_after_crossing_does_not_count(self):
    self.simulate_approach(after_only=True)

  def test_brake_recovery_respects_road_limit(self):
    self.record.update(target=23, manual_cap=23)
    self.passage(1000., speed=33., road_limit=40.)
    self.passage(1100., speed=29., road_limit=29.)
    self.assertEqual(self.record['target'], 29)

  def simulate_approach(self, brake=False, after_only=False):
    m = self.memory
    for index in range(115):
      now = 100.+index*.05
      distance = 30.-(now-100.)*40./3.6
      lat, lon = offset(37., 127., 0., -distance)
      m.gps(now, lat, lon, 0., 1.)
      m.sensor_last = now
      m.samples.append((now, 1.))
      m.pitch_sample(now, .02)
      for j in range(5):
        m.vertical.append((now-.04+j*.01, 1.))
      with patch('openpilot.selfdrive.kisapilot.bump_learning.time.time', return_value=1000.):
        m.tick(now, 40., distance if distance > 0 else None, True, False,
               gas_pressed=not after_only or distance < 0., override_eligible=True, brake_pressed=brake and index == 30)
    self.assertEqual(len(self.record.get('override_passes', [])), 0 if brake or after_only else 1)
    self.assertEqual(self.record['target'], 30)
    self.assertEqual(len(m.override_events), 0 if after_only else 1)

  def test_real_tick_tracks_pedal_until_crossing_once(self):
    self.simulate_approach()

  def test_gas_then_brake_excludes_whole_pass(self):
    self.simulate_approach(brake=True)
    self.assertEqual(self.memory.override_events[-1]['reason'], 'context_excluded')

  def test_pedal_feedback_updates_the_next_live_target(self):
    m = self.memory
    for index, speed in enumerate((35.5, 35.5, 40., 40., 26.)):
      start = 1000. + 120.*index
      braking = index == 4
      for tick in range(150):
        now = start + tick*.05
        distance = 30. - (now-start)*speed/3.6
        lat, lon = offset(37., 127., 0., -distance)
        m.gps(now, lat, lon, 0., 1.)
        m.sensor_last = now
        m.samples.append((now, 1.))
        m.pitch_sample(now, .02)
        for j in range(5):
          m.vertical.append((now-.04+j*.01, 1.))
        with patch('openpilot.selfdrive.kisapilot.bump_learning.time.time', return_value=now):
          m.tick(now, speed, distance if distance > 0. else None, manual=True,
                 gas_pressed=not braking and 0. < distance < 15.,
                 override_eligible=not braking, road_limit=50.,
                 brake_pressed=braking and 4. < distance < 12., brake_learning_eligible=True)
      self.assertEqual(self.record['target'], (30, 35, 35, 40, 26)[index])

    now = 1900.
    lat, lon = offset(37., 127., 0., -30.)
    m.gps(now, lat, lon, 0., 1.)
    applied = m.tick(now, 40., nav_distance=30.)
    self.assertEqual((applied['source'], applied['target']), ('navigation', 26))

  def test_only_eligible_braking_at_the_bump_records_a_lower_target(self):
    for brake_distance, eligible, expected in ((12., True, 25), (12., False, 30), (-8., True, 30), (None, True, 30)):
      with self.subTest(brake_distance=brake_distance, eligible=eligible):
        m = BumpMemory()
        record = m._record(37., 127., 0., True)
        for index in range(145):
          now = 100.+index*.05
          distance = 30.-(now-100.)*25./3.6
          lat, lon = offset(37., 127., 0., -distance)
          m.gps(now, lat, lon, 0., 1.)
          m.sensor_last = now
          m.samples.append((now, 1.))
          m.pitch_sample(now, .02)
          for j in range(5):
            m.vertical.append((now-.04+j*.01, 1.))
          brake = brake_distance is not None and abs(distance-brake_distance) < .17
          m.tick(now, 25., max(0., distance), manual=True, brake_pressed=brake,
                 brake_learning_eligible=eligible)
        self.assertEqual(record['target'], expected)
        self.assertEqual(record['manual_cap'], expected if expected != 30 else 50)

  def test_automatic_passes_respect_current_road_limit(self):
    for stamp in (1000., 1400.):
      self.passage(stamp, speed=30., manual=False, eligible=True, override_seconds=0., road_limit=30.)
    self.assertEqual(self.record['target'], 30)

  def test_configured_raise_limit_is_respected(self):
    self.memory.raise_limit = 0
    for stamp in (1000., 1400.):
      self.passage(stamp, speed=40.)
    self.assertEqual(self.record['target'], 30)
    self.assertNotIn('override_adjustment', self.record)


if __name__ == '__main__':
  unittest.main()
