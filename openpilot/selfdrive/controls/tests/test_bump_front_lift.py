import unittest
from collections import deque
from openpilot.selfdrive.kisapilot.bump_learning import BumpMemory, BumpPassage, offset, relative

class TestFrontLift(unittest.TestCase):
  def drive(self, pitch=True, vertical=True, sign=1., stale=False, accel=0., strong=False, distance0=10., enabled=True, reverse=False):
    detector=BumpPassage();samples=deque(maxlen=1600);released=[];events=[]
    for i in range(171):
      t=i*.01;now=100.+t
      amplitude=(2. if strong else .65) if vertical and 1.<=t<=1.25 else .03
      samples.append((now,amplitude))
      if i%10:continue
      lat,lon=offset(37.,127.,0.,5.*t)
      angle=sign*min(.014,max(0.,t-1.)*.07)
      rate=sign*.07 if 1.<t<=1.2 else 0.
      data=(now-(1. if stale else 0.),angle,rate,accel) if pitch else None
      if reverse:data=(now,angle,-abs(rate),accel)
      value=detector.update(now,18.,distance0-5.*t,(now,lat,lon,0.),samples,now,enabled,pitch=data)
      if value:released.append(t)
      if detector.event:events.append(detector.event)
    return detector,released,events
  def test_rising_front_and_weak_vertical_motion_release(self):
    d,t,events=self.drive()
    self.assertTrue(t)
    self.assertLessEqual(t[0],1.3)
    self.assertFalse(events)  # no two-axle learning evidence
  def test_pitch_alone_does_not_release(self):
    self.assertFalse(self.drive(vertical=False)[1])
  def test_weak_vertical_motion_alone_does_not_release(self):
    self.assertFalse(self.drive(pitch=False)[1])
  def test_nose_down_does_not_trigger_front_release(self):
    self.assertFalse(self.drive(sign=-1.)[1])
  def test_stale_pitch_does_not_release(self):
    self.assertFalse(self.drive(stale=True)[1])
  def test_throttle_pitch_does_not_release(self):
    self.assertFalse(self.drive(accel=1.)[1])
  def test_too_far_or_disabled_keeps_limit(self):
    self.assertFalse(self.drive(distance0=30.)[1])
    self.assertFalse(self.drive(enabled=False)[1])
  def test_existing_strong_impact_works_without_pose(self):
    self.assertTrue(self.drive(pitch=False,strong=True)[1])
  def test_first_lift_does_not_match_next_bump(self):
    d,t,_=self.drive()
    self.assertIsNotNone(d.released)
    anchor=d.released
    self.assertFalse(d.matches(101.7,(*offset(anchor['lat'],anchor['lon'],0.,10.),0.)))
  def test_rear_axle_and_crossing_speed_survive_cleared_map_distance(self):
    detector = BumpPassage()
    samples = deque(maxlen=1600)
    events = []
    traveled = 0.
    for i in range(230):
      t = i*.01
      now = 100.+t
      speed = 18. if t <= 1.25 else 21.
      traveled += speed/3.6*.01
      impact = .68 <= t <= .72 or 1.24 <= t <= 1.29
      samples.append((now, 2.4 if impact else .05))
      if i%5:
        continue
      point = (now, *offset(37.,127.,0.,traveled), 0.)
      map_distance = 4.8-traveled
      detector.update(now,speed,map_distance if map_distance > 0. else None,point,samples,now)
      if detector.event:
        events.append(detector.event)
    self.assertEqual(len(events),1)
    self.assertLess(events[0]['remaining'],0.)
    self.assertAlmostEqual(events[0]['speed'],18.)
    self.assertTrue(2.4 <= events[0]['axle_distance'] <= 3.8)

  def test_consistent_sensor_positions_are_used_on_the_next_approach(self):
    memory = BumpMemory()
    record = memory._record(37.,127.,0.,True)
    lat, lon = offset(37.,127.,0.,5.)
    for i, now in enumerate((100.,200.,300.)):
      event = dict(time=now, impact_time=now-1., speed=30., lat=37., lon=127.,
                   heading=0., observed_lat=lat, observed_lon=lon)
      self.assertEqual(memory.observe_passage(event),i == 2)
    restored = BumpMemory(memory.export())
    current_lat,current_lon = offset(37.,127.,0.,-20.)
    restored.gps(400.,current_lat,current_lon,0.,1.)
    notice = restored.tick(400.,30.,20.)
    self.assertTrue(notice['position_corrected'])
    self.assertAlmostEqual(notice['distance'],22.,places=4)
    self.assertAlmostEqual(relative(37.,127.,0.,record)[0],2.,places=4)

  def test_opposite_pitch_rate_does_not_release(self):
    self.assertFalse(self.drive(reverse=True)[1])


class TestEntryProfile(unittest.TestCase):
  def profile(self, speed=30., rate=.13, pulse=2.6, delay=0.):
    m = BumpMemory()
    for i in range(-25, 41):
      t = i*.01
      m.vertical.append((100.+t, pulse if delay <= t < delay+.04 else 0.))
      if i % 10 == 0:
        m.pitch_sample(100.+t, rate)
    return m.front_profile(100., speed)

  def test_sharp_edge_requires_vertical_and_pitch_evidence(self):
    self.assertTrue(self.profile()['sharp'])
    self.assertFalse(self.profile(rate=0.)['sharp'])
    self.assertFalse(self.profile(delay=.32)['sharp'])
    self.assertFalse(self.profile(speed=60.)['sharp'])
    self.assertFalse(self.profile(pulse=1., rate=.15)['smooth'])
    self.assertTrue(self.profile(pulse=.5, rate=.02)['smooth'])
    self.assertIsNone(BumpMemory().front_profile(100., 30.))

  def test_front_hit_lowers_next_target_despite_gas(self):
    for peak, expected in ((2.6, 23), (4., 23)):
      m = BumpMemory()
      record = m._record(37., 127., 0., True)
      m.finish_pass(record, peak, 4, 200, 36., True, False, 100., .8, True, front=self.profile(pulse=peak))
      self.assertEqual(record['target'], expected)
      self.assertFalse(record.get('override_passes'))
      self.assertEqual(BumpMemory(m.export()).records[0]['target'], expected)
