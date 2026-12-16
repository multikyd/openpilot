import copy
import math
import unittest
from types import SimpleNamespace as NS
from openpilot.selfdrive.kisapilot.signal_follow import SignalFollowAssist, red_approach


def signal(distance=200.,speed=50/3.6):
  return dict(ts=100.,context_ts=100.,lat=37.+math.degrees(distance/6371000),lon=127.,distance=distance,
    navigation=dict(lat=37.,lon=127.,age=0.,speed=speed*3.6,bearing=0.,turn=-1,turn_distance=1000.,lane_points=[]),
    gps=dict(valid=True,age=0.,accuracy=1.,lat=37.,lon=127.,bearing=0.,speed=speed),
    movements={d:dict(state='RED_LIGHT_ON' if d=='straight' else 'UNAVAILABLE',remain=60.) for d in ['straight','left','right','uturn']})


def lead(distance=55.):
  return NS(present=True,radar=True,modelProb=.95,dRel=distance,vRel=-3.,aLeadK=-.8,vLead=10.)


class TestEarlierNavigationSignal(unittest.TestCase):
  def test_50_kph_verified_red_is_accepted_at_200m(self):
    self.assertEqual(red_approach(signal(),100.,50/3.6),(True,'red_ahead'))

  def test_outer_range_remains_bounded(self):
    self.assertFalse(red_approach(signal(230.),100.,50/3.6)[0])
    self.assertFalse(red_approach(signal(310.,20.),100.,20.)[0])

  def test_near_stop_is_left_to_existing_controller(self):
    self.assertFalse(red_approach(signal(15.),100.,50/3.6)[0])

  def test_green_and_wrong_movement_are_rejected(self):
    s=signal();s['movements']['straight']['state']='GREEN_LIGHT_ON'
    self.assertFalse(red_approach(s,100.,50/3.6)[0])
    s=signal();s['navigation'].update(turn=12,turn_distance=200.)
    self.assertFalse(red_approach(s,100.,50/3.6)[0])

  def test_stale_and_mismatched_positions_remain_rejected(self):
    self.assertFalse(red_approach(signal(),104.,50/3.6)[0])
    s=signal();s['gps']['lon']+=.001
    self.assertFalse(red_approach(s,100.,50/3.6)[0])

  def test_coast_starts_before_half_second_and_ramps(self):
    h=SignalFollowAssist();values=[]
    for i in range(8):
      h.update(signal(),100.,.05,50/3.6,lead(),True)
      values.append(h.strength)
    self.assertGreater(values[-1],0.)
    self.assertLess(values[-1],.3)
    self.assertTrue(all(0<=b-a<=.04+1e-9 for a,b in zip(values,values[1:])))

  def test_farther_slowing_lead_builds_bounded_gap(self):
    h=SignalFollowAssist()
    for _ in range(40):h.update(signal(),100.,.05,50/3.6,lead(),True)
    self.assertGreater(h.gap_extra,0.)
    self.assertLessEqual(h.gap_extra,.25)
    self.assertEqual(h.cruise_accel(1.5),0.)

  def test_no_lead_suppresses_acceleration_but_adds_no_gap(self):
    h=SignalFollowAssist();l=lead();l.present=False
    for _ in range(40):h.update(signal(),100.,.05,50/3.6,l,True)
    self.assertEqual(h.gap_extra,0.)
    self.assertEqual(h.cruise_accel(1.5),0.)
    self.assertEqual(h.cruise_accel(-.5),-.5)

  def test_driver_override_and_low_speed_reset_assistance(self):
    for override,speed in [(True,50/3.6),(False,1.)]:
      h=SignalFollowAssist()
      for _ in range(40):h.update(signal(),100.,.05,50/3.6,lead(),True)
      h.update(signal(),100.,.05,speed,lead(),True,override)
      self.assertEqual((h.strength,h.gap_extra),(0.,0.))


class TestStoppedSignalQueue(unittest.TestCase):
  def setUp(self):
    self.assist = SignalFollowAssist()
    self.front = NS(present=True, radar=True, radarTrackId=7, modelProb=.99, dPath=.1,
                    vLead=0., vRel=-5., aLeadK=0., dRel=24.)
    self.other = NS(present=False)
    self.now = 100.

  def tick(self, count=1, *, distance=48., fresh=True, speed=5.):
    for _ in range(count):
      self.now += .05
      self.front.dRel -= speed*.05
      light = signal(distance, speed)
      light['ts'] = light['context_ts'] = self.now
      self.assist.update(light, self.now, .05, speed, self.front, True, other=self.other,
                         radar_stamp=self.now if fresh else self.now-.3)

  def test_queue_removes_only_extra_gap(self):
    self.tick(8)
    self.assertGreater(self.assist.gap_extra, 0.)
    self.assertNotEqual(self.assist.reason, 'active_queue')
    self.tick(34)
    self.assertEqual(self.assist.reason, 'active_queue')
    self.assertEqual(self.assist.gap_extra, 0.)
    self.assertEqual(self.assist.cruise_accel(1.5), 0.)
    self.assertEqual(self.assist.cruise_accel(-.6), -.6)
    self.front.present = False
    self.tick()
    self.assertEqual(self.assist.reason, 'active_coast')
    self.assertEqual(self.assist.queue_time, 0.)
    self.assertEqual(self.assist.cruise_accel(1.5), 0.)

  def test_stale_adjacent_or_conflicting_lead_keeps_signal_gap(self):
    for case in ('stale', 'adjacent', 'moving', 'conflict', 'near_signal', 'vision', 'weak'):
      with self.subTest(case=case):
        self.setUp()
        if case == 'adjacent':
          self.front.dPath = 2.
        if case == 'moving':
          self.front.vLead = 1.
        if case == 'conflict':
          self.other = NS(present=True, radar=True, radarTrackId=8, dRel=10.)
        if case == 'vision':
          self.front.radar = False
        if case == 'weak':
          self.front.modelProb = .6
        self.tick(30, distance=23. if case == 'near_signal' else 48., fresh=case != 'stale')
        self.assertGreater(self.assist.gap_extra, 0.)
        self.assertNotEqual(self.assist.reason, 'active_queue')

  def test_track_switch_and_duplicate_frames_do_not_confirm(self):
    self.tick(9)
    self.front.radarTrackId += 1
    self.tick(6)
    for _ in range(30):
      light = signal(48., 5.)
      self.assist.update(light, self.now, .05, 5., self.front, True, other=self.other, radar_stamp=self.now)
    self.assertLess(self.assist.queue_time, .5)
    self.assertGreater(self.assist.gap_extra, 0.)
    self.tick(12)
    self.assertEqual(self.assist.reason, 'active_queue')
    self.tick(speed=0.)
    self.assertEqual(self.assist.reason, 'inactive')
    self.assertIsNone(self.assist.queue_track)


  def test_driving_policy_preserves_nearer_stop_or_hold(self):
    import ast
    from pathlib import Path
    from unittest.mock import Mock
    import numpy as np
    path = Path(__file__).parents[2]/'kisapilot/driving_policy.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == '_update_signal_follow')
    env = dict(time=NS(monotonic=lambda: 100.), np=np, DT_MDL=.05, XState=NS(lead=0))
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), env)

    class Messages(dict):
      def all_checks(self, services):
        return True

    cs = NS(vEgo=5., gasPressed=False, brakePressed=False, steeringPressed=False, leftBlinker=False,
            rightBlinker=False, steeringAngleDeg=0., standstill=False)
    sm = Messages(carState=cs, radarState=NS(leadOne=self.front, leadTwo=self.other),
                  carControl=NS(longActive=True), modelV2=NS(position=NS(x=[21.]*33)), kisaNavigation=NS())
    sm.alive = dict.fromkeys(sm, True)
    sm.logMonoTime = dict.fromkeys(sm, 100_000_000_000)
    assist = NS(enabled=True, strength=0., gap_extra=0., update=Mock())
    policy = NS(signal_follow=assist, _signal_snapshot={}, _signal_read_time=100., _signal_log_time=100.,
                _signal_was_active=False, trafficLightDetectMode=1, desireState=0., xState=0, stop_distance=3.,
                user_stop_distance=-1., soft_hold_active=False, navigation_hold_stop=False)
    def stamp():
      env['_update_signal_follow'](policy, sm)
      return assist.update.call_args.kwargs['radar_stamp']
    self.assertEqual(stamp(), 100.)
    for obj, key, value in ((sm['modelV2'].position, 'x', [10.]*33), (cs, 'standstill', True),
                            (policy, 'xState', 3), (policy, 'soft_hold_active', True),
                            (policy, 'user_stop_distance', 10.), (policy, 'navigation_hold_stop', True)):
      old = getattr(obj, key)
      setattr(obj, key, value)
      self.assertIsNone(stamp(), key)
      setattr(obj, key, old)
