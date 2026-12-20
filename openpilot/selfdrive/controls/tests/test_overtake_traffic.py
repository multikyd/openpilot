import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

spec = importlib.util.spec_from_file_location('traffic_test_module', Path(__file__).parents[1]/'lib/overtake_traffic.py')
m = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = m
spec.loader.exec_module(m)


def vehicle(track, distance, speed, path=0.):
  return NS(present=True, radar=True, radarTrackId=track, dRel=distance, vLead=speed/3.6, dPath=path)


class TestTrafficAssessment(unittest.TestCase):
  def setUp(self):
    self.x = dict(ego_speed=100./3.6, fresh=True, limit_valid=True, road_limit=110./3.6, set_speed=120./3.6,
                  lead=vehicle(1, 40., 100.), center=[], left=[], right=[])

  def assess(self, **kw):
    return m.assess_traffic(**dict(self.x, **kw))

  def test_limit_speed_respected_even_with_large_cruise_offset_and_fast_sides(self):
    result = self.assess(lead=vehicle(1, 40., 110.), set_speed=130./3.6,
                         left=[vehicle(2, 30., 125., 3.5)], right=[vehicle(3, 25., 125., -3.5)])
    self.assertEqual((result.eligible, result.reason), (False, 'respect_road_limit'))

  def test_no_detection_is_unknown_not_empty_road(self):
    result = self.assess()
    self.assertFalse(result.eligible)
    self.assertEqual(result.reason, 'insufficient_traffic_evidence')
    self.assertEqual(result.ahead_gap, 0.)

  def test_both_faster_sides_support_slow_lead_without_claiming_an_ahead_gap(self):
    result = self.assess(left=[vehicle(2, 30., 115., 3.5)], right=[vehicle(3, 20., 112., -3.5)])
    self.assertEqual((result.eligible, result.reason), (True, 'both_adjacent_lanes_faster'))
    self.assertEqual(result.ahead_gap, 0.)

  def test_one_fast_car_on_one_side_is_insufficient(self):
    self.assertFalse(self.assess(left=[vehicle(2, 30., 130., 3.5)]).eligible)

  def test_queue_vetoes_faster_sides(self):
    result = self.assess(center=[vehicle(2, 75., 98.)],
                         left=[vehicle(3, 30., 115., 3.5)], right=[vehicle(4, 20., 115., -3.5)])
    self.assertEqual((result.eligible, result.reason), (False, 'following_traffic'))
    self.assertEqual(result.ahead_gap, 35.)

  def test_observed_large_gap_supports_candidate(self):
    result = self.assess(center=[vehicle(2, 140., 110.)])
    self.assertEqual((result.eligible, result.reason), (True, 'observed_large_ahead_gap'))
    self.assertEqual(result.ahead_gap, 100.)

  def test_nearest_same_lane_vehicle_vetoes_distant_car(self):
    result = self.assess(center=[vehicle(2, 140., 115.), vehicle(3, 65., 100.)])
    self.assertEqual(result.reason, 'following_traffic')

  def test_adjacent_cut_in_and_original_id_are_not_a_second_lead(self):
    result = self.assess(center=[vehicle(1, 145., 110.), vehicle(2, 140., 110., 2.)])
    self.assertFalse(result.eligible)

  def test_stale_unknown_or_nonfinite_limit_never_allows_entry(self):
    for kw in (dict(fresh=False), dict(limit_valid=False), dict(road_limit=0.), dict(road_limit=float('nan'))):
      self.assertFalse(self.assess(center=[vehicle(2, 140., 110.)], **kw).eligible)

  def test_side_flow_rejects_invalid_opposing_and_out_of_lane_objects(self):
    for item in (vehicle(2, 30., -100., 3.5), vehicle(2, 30., 120., 7.), vehicle(2, 300., 120., 3.5)):
      result = self.assess(left=[item], right=[vehicle(3, 20., 115., -3.5)])
      self.assertFalse(result.left_faster)
      self.assertFalse(result.eligible)

  def test_left_approach_is_not_an_invitation(self):
    # KYD: both adjacent streams are faster, but the left car is catching us.
    case = dict(ego_speed=100/3.6, left=[vehicle(2, -40., 136., 3.4)], right=[vehicle(3, 50., 115., -3.4)])
    self.assertFalse(self.assess(**case).eligible)

  def test_large_center_gap_does_not_override_a_left_conflict(self):
    for distance, speed in ((0., 100.), (45., 70.), (-15., 80.), (-40., 136.), (-30., float('nan'))):
      with self.subTest(distance=distance, speed=speed):
        result = self.assess(ego_speed=100/3.6, center=[vehicle(2, 150., 110.)], left=[vehicle(3, distance, speed, 3.5)])
        self.assertFalse(result.eligible)

  def test_receding_and_distant_traffic_preserve_existing_decision(self):
    for distance, speed in ((-60., 90.), (65., 120.), (-110., 120.)):
      self.assertTrue(self.assess(ego_speed=100/3.6, center=[vehicle(2, 150., 110.)],
                                  left=[vehicle(3, distance, speed, 3.5)]).eligible)

  def test_invalid_ego_speed_cannot_confirm(self):
    for speed in (float('nan'), -1., 0.):
      self.assertFalse(self.assess(ego_speed=speed, center=[vehicle(2, 150., 110.)]).eligible)


class TestAdviceConfirmation(unittest.TestCase):
  def test_display_counts_existing_confirmation_without_extra_delay(self):
    h = m.OvertakeAdviceConfirmation()
    self.assertEqual(h.countdown, 0)
    for tick in range(61):
      self.assertEqual(h.update(10. + tick / 20., True, 40), tick == 60)
      self.assertEqual(h.countdown, 3 - tick // 20)
    h.update(13.05, True, 41)
    self.assertEqual(h.countdown, 3)
    h.update(13.10, False, 41)
    self.assertEqual(h.countdown, 0)

  def test_same_lead_requires_three_seconds(self):
    h = m.OvertakeAdviceConfirmation()
    self.assertFalse(h.update(10., True, 40))
    for i in range(1, 60):
      self.assertFalse(h.update(10.+i*.05, True, 40))
    self.assertTrue(h.update(13., True, 40))
    self.assertFalse(h.update(13.05, False, 40))

  def test_target_change_gap_and_duplicate_time_do_not_create_confirmation(self):
    for mode in ('target', 'gap', 'duplicate'):
      h = m.OvertakeAdviceConfirmation()
      for i in range(60):
        h.update(10.+i*.05, True, 40)
      if mode == 'target':
        self.assertFalse(h.update(13., True, 41))
      elif mode == 'gap':
        self.assertFalse(h.update(14., True, 40))
      else:
        for _ in range(100):
          self.assertFalse(h.update(12.95, True, 40))


class TestFarLeadContinuity(unittest.TestCase):
  def setUp(self):
    self.h = m.OvertakeAdviceConfirmation()
    self.lead = vehicle(38, 117.1, 98.)
    self.lead.modelProb = .912
    for i in range(51):
      self.h.update(i*.05, True, 38, self.lead, [self.lead])

  def sample(self, now, prob, eligible=True, other=()):
    self.lead.modelProb = prob
    return self.h.update(now, eligible, self.lead.radarTrackId, self.lead, [self.lead, *other])

  def test_test29_track_38_dip_does_not_advance_confirmation(self):
    self.lead.dRel, self.lead.dPath = 116.95, -.195
    self.assertFalse(self.sample(2.558, .892))
    self.lead.dRel, self.lead.dPath = 116.85, -.052
    self.assertFalse(self.sample(2.599, .938))
    self.assertEqual(self.h.duration, 2.)
    for i in range(1, 20):
      self.assertFalse(self.sample(2.599+i*.05, .95))
    self.assertTrue(self.sample(3.60, .95))
    self.assertFalse(self.sample(3.65, .89))
    self.assertEqual(self.h.duration, 0.)

  def test_second_dip_and_timeout_reset(self):
    self.sample(2.55, .89)
    self.sample(2.6, .95)
    self.sample(2.65, .89)
    self.assertEqual(self.h.duration, 0.)
    self.setUp()
    self.sample(2.55, .89)
    self.sample(2.68, .95)
    self.assertEqual(self.h.duration, 0.)

  def test_hazards_and_lost_tracks_never_bridge(self):
    for changes in ({'radar': False}, {'radarTrackId': 40}, {'dRel': 90.}, {'vLead': 10.}, {'dPath': 1.2}):
      self.setUp()
      vars(self.lead).update(changes)
      self.assertFalse(self.sample(2.55, .89))
      self.assertEqual(self.h.duration, 0.)
    for kwargs in ({'eligible': False}, {'other': [vehicle(41, 80., 70.)]}):
      self.setUp()
      self.sample(2.55, .89, **kwargs)
      self.assertEqual(self.h.duration, 0.)


if __name__ == '__main__':
  unittest.main()
