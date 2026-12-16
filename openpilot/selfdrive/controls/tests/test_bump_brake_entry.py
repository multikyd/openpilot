import ast
from pathlib import Path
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
    self.assertIn('self.mpc.source == log.LongitudinalPlan.LongitudinalPlanSource.cruise', ast.unparse(entry))


if __name__=='__main__':unittest.main()
