"""Exercise TBT requests and the real SPAS sender without native car dependencies."""
import importlib.util
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[4]


def load(name, path):
  spec = importlib.util.spec_from_file_location(name, path)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


sender = load('stationary_sender', ROOT/'opendbc_repo/opendbc/car/hyundai/blinker_test.py')
with patch.dict(sys.modules, {'opendbc.car.hyundai.blinker_test': sender}):
  tbt = load('stationary_tbt', ROOT/'openpilot/selfdrive/kisapilot/tbt_blinker.py')


class TestStationaryTbt(unittest.TestCase):
  def setUp(self):
    self.temp = tempfile.TemporaryDirectory()
    self.addCleanup(self.temp.cleanup)
    self.path = Path(self.temp.name)/'request.json'
    self.cancel = Path(self.temp.name)/'cancel.json'
    self.cs = NS(canValid=True, blinkerStalkSupported=True, blinkerStalkValid=True,
                 gearShifter='drive', standstill=True, vEgo=0., gasPressed=False,
                 brakePressed=False, steeringAngleDeg=0., leftBlinker=False, rightBlinker=False,
                 leftBlinkerStalk=False, rightBlinkerStalk=False, doorOpen=False, seatbeltUnlatched=False)
    self.cc = NS(longActive=False, latActive=False, enabled=False)
    self.requester = tbt.TbtBlinker(self.path, self.cancel)

  def request(self, distance=40., width=5., now=100., code=13, lanes=0, lane_width=0.):
    self.requester.update(now, code, distance, .1, self.cs, True, next_road_width=width, lane_count=lanes, lane_width=lane_width)
    return sender.read_json(self.path)

  def test_garage_requires_two_distinct_fixes_and_new_guidance(self):
    class Messages(dict):
      valid = alive = {"gps": True}
      logMonoTime = {"gps": 100_000_000_000}

    sm = Messages(gps=NS(hasFix=False, horizontalAccuracy=1., latitude=37., longitude=127.))
    ready = self.requester.position_ready
    for code in (12, 13):
      self.requester.update(100., code, 10., .1, self.cs, True, position_ready=ready(100., sm, "gps", 100.))
      self.assertFalse(self.path.exists())
    sm["gps"].hasFix = True
    self.assertFalse(ready(100., sm, "gps", 100.))
    self.assertFalse(ready(100.1, sm, "gps", 100.1))
    sm.logMonoTime["gps"] += 200_000_000
    self.assertFalse(ready(100.3, sm, "gps", 100.1))
    self.assertTrue(ready(100.4, sm, "gps", 100.3))
    self.assertEqual(self.request(10., now=100.4)["action"], "right")
    self.requester.update(100.5, 12, 25., .1, self.cs, True, position_ready=False)
    self.assertEqual(sender.read_json(self.path)["action"], "off")
    self.assertFalse(ready(102., sm, "gps", 102.))
    sm["gps"].horizontalAccuracy = 99.
    sm.logMonoTime["gps"] = 102_000_000_000
    self.assertFalse(ready(102., sm, "gps", 102.))

  def test_scc_stop_without_driver_brake_or_op_long_requests_and_sends(self):
    req = self.request()
    self.assertEqual(req['action'], 'right')
    self.assertTrue(req['stationary'])
    self.assertEqual(req['deadline'], 220.)
    tx = sender.BlinkerTestSender(self.path, Path(self.temp.name)/'status.json', self.cancel, tbt=True)
    self.assertEqual(tx.update(100., self.cs, self.cc, True), 0)
    self.assertEqual(tx.update(100.02, self.cs, self.cc, True), 4)
    self.assertEqual(tx.reason, 'ok')

    self.cs.rightBlinker = True
    tx.update(100.12, self.cs, self.cc, True)
    status = sender.active_status(100.13, tx.status_path, self.cancel)
    self.assertTrue(status["tbt"] and status["lamp_confirmed"])
    self.assertEqual(sender.active_status(100.4, tx.status_path, self.cancel), {})
    sender.write_json(self.cancel, {"id": status["id"]})
    self.assertEqual(sender.active_status(100.14, tx.status_path, self.cancel), {})

  def test_lane_count_boundaries(self):
    def check(kph, lanes, left, right, width=0.):
      self.cs.standstill = not kph
      self.cs.vEgo = kph/3.6
      for code, limit in ((12, left), (13, right)):
        with self.subTest(kph=kph, lanes=lanes, code=code):
          self.path.unlink(missing_ok=True)
          self.requester = tbt.TbtBlinker(self.path, self.cancel)
          self.assertEqual(self.request(limit+.01, 10., code=code, lanes=lanes, lane_width=width), {})
          req = self.request(limit-.001, 10., code=code, lanes=lanes, lane_width=width)
          self.assertEqual(req["action"], "left" if code == 12 else "right")
    for lanes in (None, True, 0, 1, 2, 13):
      check(30, lanes, 62.5, 40.)
    for lanes in (3, 4, 5, 12):
      extra = min(3, lanes-2)
      check(30, lanes, 62.5 + extra*30/10.8, 40. + 3*extra)
    check(0, 5, 82., 69.)
    check(10, 5, 12.*10/3.6, 10.5*10/3.6)
    check(40, 5, 90., 40*4/3.6+9, 3.5)

  def test_stopped_distance_doubles_to_40_60_meters(self):
    for width, boundary in ((0.,40.),(5.,40.),(7.5,50.),(10.,60.),(20.,60.)):
      self.path.unlink(missing_ok=True)
      self.requester = tbt.TbtBlinker(self.path, self.cancel)
      self.assertEqual(self.request(boundary, width)['action'], 'right')
      self.path.unlink()
      self.requester = tbt.TbtBlinker(self.path, self.cancel)
      self.assertEqual(self.request(boundary+.01, width), {})

  def test_direction_specific_moving_windows(self):
    self.cs.standstill = False
    for speed, left, right in ((10., 10./3.6*12., 25.), (15., 50., 37.5), (20., 50., 40.),
                               (30., 62.5, 40.), (40., 70., 40./3.6*4.), (50., 70., 50./3.6*4.)):
      self.cs.vEgo = speed/3.6
      for code, action, boundary in ((12, 'left', left), (16, 'left', left), (13, 'right', right), (19, 'right', right)):
        with self.subTest(speed=speed, code=code):
          self.path.unlink(missing_ok=True)
          self.requester = tbt.TbtBlinker(self.path, self.cancel)
          self.assertEqual(self.request(boundary+.01, code=code), {})
          req = self.request(boundary, code=code)
          self.assertEqual(req['action'], action)
          self.assertEqual(req['deadline'], 115.)

  def test_crawl_needs_matching_steering_and_nearby_guidance(self):
    self.cs.standstill, self.cs.vEgo = False, .7
    for code, sign, action in ((12, 1, 'left'), (13, -1, 'right')):
      with self.subTest(code=code):
        self.requester = tbt.TbtBlinker(self.path, self.cancel)
        self.path.unlink(missing_ok=True)
        self.cs.steeringAngleDeg = -sign*45.
        self.assertEqual(self.request(23., code=code), {})
        self.cs.steeringAngleDeg = sign*41.
        self.assertEqual(self.request(26., code=code), {})
        self.assertEqual(self.request(23., code=code)['action'], action)

  def test_left_wait_and_moving_to_wait_deadline(self):
    self.assertEqual(self.request(70.01, width=10., code=12), {})
    self.assertEqual(self.request(70., width=10., code=12)['deadline'], 220.)
    self.requester = tbt.TbtBlinker(self.path, self.cancel)
    self.cs.standstill, self.cs.vEgo = False, 15./3.6
    self.assertEqual(self.request(30., code=12)['deadline'], 115.)
    self.cs.standstill, self.cs.vEgo = True, 0.
    self.assertEqual(self.request(20., now=105., code=12)['deadline'], 220.)
    self.assertEqual(self.request(20., now=220., code=12)['action'], 'off')

  def test_gas_stale_nav_gear_and_manual_stalk_still_block(self):
    for field, value in (('gasPressed',True),('gearShifter','neutral'),('leftBlinkerStalk',True),
                         ('canValid',False),('blinkerStalkValid',False),('vEgo',.06)):
      self.path.unlink(missing_ok=True)
      self.requester = tbt.TbtBlinker(self.path, self.cancel)
      old = getattr(self.cs,field)
      setattr(self.cs,field,value)
      self.assertEqual(self.request(), {}, field)
      setattr(self.cs,field,old)
    self.requester.update(100., 13, 30., 2.01, self.cs, True)
    self.assertEqual(sender.read_json(self.path), {})

  def test_wheel_return_releases_both_directions_and_stays_off(self):
    self.cs.standstill, self.cs.vEgo = False, 5.
    for code, sign, action, command in ((12, 1, 'left', 3), (13, -1, 'right', 4)):
      with self.subTest(action=action):
        self.requester = tbt.TbtBlinker(self.path, self.cancel)
        tx = sender.BlinkerTestSender(self.path, Path(self.temp.name)/'status.json', self.cancel, tbt=True)
        self.cs.steeringAngleDeg = sign*85
        self.assertEqual(self.request(10., code=code)['action'], action)
        self.assertEqual(tx.update(100., self.cs, self.cc, True), 0)
        self.assertEqual(tx.update(100.02, self.cs, self.cc, True), command)
        for i, angle in enumerate((36, 12, 28, 14), 1):
          self.cs.steeringAngleDeg = sign*angle
          self.assertEqual(self.request(5., now=100.+i/10, code=code)['action'], action)
        self.cs.steeringAngleDeg = sign*6
        for i in range(5, 11):
          self.assertEqual(self.request(4., now=100.+i/10, code=code)['action'], action)
          self.assertEqual(tx.update(100.+i/10, self.cs, self.cc, True), command)
        self.assertEqual(self.request(4., now=101.1, code=code)['action'], 'off')
        self.assertEqual(tx.update(101.12, self.cs, self.cc, True), 0)
        self.assertEqual(self.request(3., now=101.2, code=code)['action'], 'off')

  def test_wheel_return_requires_recent_samples_and_movement(self):
    self.cs.standstill, self.cs.vEgo = False, 5.
    for t, angle, distance in ((0., -80, 12.), (.1, 0, 10.), (.2, 0, 7.), (.5, 0, 5.)):
      self.cs.steeringAngleDeg = angle
      self.assertEqual(self.request(distance, now=100.+t)['action'], 'right')
    self.cs.standstill, self.cs.vEgo = True, 0.
    self.assertEqual(self.request(4., now=100.6)['action'], 'right')
    self.cs.standstill, self.cs.vEgo = False, 5.
    self.assertEqual(self.request(3., now=100.7)['action'], 'right')
    for i in range(8, 13):
      self.assertEqual(self.request(2., now=100.+i/10)['action'], 'right')
    self.assertEqual(self.request(2., now=101.3)['action'], 'off')

  def test_return_after_navigation_advances_needs_new_car_sample(self):
    self.cs.standstill, self.cs.vEgo = False, 5.
    self.cs.steeringAngleDeg = 90.
    self.request(5., code=12)
    self.cs.steeringAngleDeg = 7.
    for now, sample, expected in ((100.1, 100.1, 'left'), (100.2, 100.1, 'left'), (100.3, 100.3, 'left'),
                                  (100.5, 100.5, 'left'), (100.7, 100.5, 'left'), (100.71, 100.7, 'off')):
      self.requester.update(now, 13, 80., .1, self.cs, True, car_sample_time=sample)
      self.assertEqual(sender.read_json(self.path)['action'], expected)

  def test_shallow_turn_waits_for_stable_return(self):
    self.cs.standstill, self.cs.vEgo = False, 5.
    self.cs.steeringAngleDeg = -35.
    self.request(8.)
    self.cs.steeringAngleDeg = 0.
    for t in (.1, .2, .3, .4):
      self.assertEqual(self.request(5., now=100.+t)['action'], 'right')
    self.assertEqual(self.request(4., now=100.51)['action'], 'right')
    self.assertEqual(self.request(4., now=100.7)['action'], 'off')

  def test_two_lane_slow_left_approach(self):
    self.cs.standstill = False
    for kph, boundary in ((8., 8./3.6*12.), (12., 40.), (14., 14./3.6*12.), (18., 50.), (20., 50.)):
      self.cs.vEgo = kph/3.6
      self.path.unlink(missing_ok=True)
      self.requester = tbt.TbtBlinker(self.path, self.cancel)
      self.assertEqual(self.request(boundary+.1, code=12, lanes=2), {})
      self.assertEqual(self.request(boundary, code=12, lanes=2)['action'], 'left')

  def test_stop_before_request_does_not_extend_moving_deadline(self):
    self.assertEqual(self.request(100., code=12), {})
    self.cs.standstill, self.cs.vEgo = False, 5.
    self.assertEqual(self.request(30., code=12, now=101.)['deadline'], 116.)
    self.cs.standstill, self.cs.vEgo = True, 0.
    self.assertEqual(self.request(5., code=12, now=116.)['action'], 'off')

  def test_red_light_mid_left_turn_after_handoff(self):
    self.cs.standstill, self.cs.vEgo, self.cs.steeringAngleDeg = False, 4., 85.
    first = self.request(6., code=12)
    self.assertEqual(self.request(85., code=13, now=100.1)['action'], 'left')
    self.cs.standstill, self.cs.vEgo, self.cs.steeringAngleDeg = True, 0., 0.
    for i in range(2, 302):
      req = self.request(85., code=13, now=100.+i/10)
      self.assertEqual((req['action'], req['id'], req['deadline']), ('left', first['id'], 220.))
    self.cs.standstill, self.cs.vEgo = False, 3.
    for i in range(6):
      self.assertEqual(self.request(85., code=13, now=130.2+i/10)['action'], 'left')
    self.assertEqual(self.request(85., code=13, now=130.8)['action'], 'off')

  def test_sender_sees_standstill_before_navigation(self):
    self.cs.standstill, self.cs.vEgo, self.cs.steeringAngleDeg = False, 4., 85.
    tx = sender.BlinkerTestSender(self.path, Path(self.temp.name)/'status.json', self.cancel, tbt=True)
    first = self.request(6., code=12)
    self.assertEqual(tx.update(100., self.cs, self.cc, True), 0)
    self.assertEqual(tx.update(100.02, self.cs, self.cc, True), 3)
    self.cs.standstill, self.cs.vEgo = True, 0.
    self.assertIsNone(tx.update(100.04, self.cs, self.cc, True))
    self.assertEqual(self.request(80., code=13, now=100.1)['id'], first['id'])
    self.assertEqual(tx.update(100.12, self.cs, self.cc, True), 3)
    self.assertEqual(tx.update(100.46, self.cs, self.cc, True), 0)

  def test_handoff_wait_has_absolute_deadline(self):
    self.cs.standstill, self.cs.vEgo, self.cs.steeringAngleDeg = False, 4., 85.
    self.request(6., code=12)
    self.cs.standstill, self.cs.vEgo = True, 0.
    for now in (100.1, 150., 219.9):
      self.assertEqual(self.request(90., code=0, now=now)['action'], 'left')
    self.assertEqual(self.request(90., code=0, now=220.)['action'], 'off')

  def test_turn_handoff_preserves_request_until_continuous_center(self):
    self.cs.standstill, self.cs.vEgo = False, 5.
    for code, sign, action in ((12, 1, 'left'), (19, -1, 'right')):
      for following, dist in ((0, 0.), (51, 150.), (13, 23.), (12, 22.), (code, -6.)):
        with self.subTest(code=code, following=following, dist=dist):
          self.requester = tbt.TbtBlinker(self.path, self.cancel)
          self.cs.steeringAngleDeg = 0.
          first = self.request(6., code=code)
          for i, angle in enumerate((78, 4, 0, 0, 38, 14, 12, 8, 4, 0, 0, 0, 0), 1):
            self.cs.steeringAngleDeg = angle*sign
            current = self.request(dist, now=100.+i/10, code=following)
            self.assertEqual(current['action'], action)
            for key in ('id', 'voice_id', 'start', 'deadline'):
              self.assertEqual(current[key], first[key])
          self.assertEqual(self.request(dist, now=101.4, code=following)['action'], 'off')

  def test_navigation_ends_before_slow_turn_entry(self):
    self.cs.standstill, self.cs.vEgo = False, 7.5
    for code, sign, action in ((12, 1, 'left'), (13, -1, 'right')):
      with self.subTest(code=code):
        self.requester = tbt.TbtBlinker(self.path, self.cancel)
        self.cs.steeringAngleDeg = 0.
        first = self.request(5., code=code)
        for i in range(1, 83):
          self.cs.steeringAngleDeg = (7. if i < 16 else 85.) * sign
          req = self.request(-5., code=-1, now=100.+i/10)
          self.assertEqual((req['id'], req['action'], req['deadline']), (first['id'], action, 115.))
        self.cs.steeringAngleDeg = 0.
        for i in range(83, 89):
          self.assertEqual(self.request(-5., code=-1, now=100.+i/10)['action'], action)
        self.assertEqual(self.request(-5., code=-1, now=108.9)['action'], 'off')

  def test_early_handoff_requires_live_nearby_turn_and_timely_entry(self):
    self.cs.standstill, self.cs.vEgo = False, 5.
    self.assertEqual(self.request(0., code=-1), {})
    for change in ('late', 'stale', 'opposite', 'far', 'stop', 'conflict'):
      with self.subTest(change=change):
        self.cs.standstill, self.cs.vEgo, self.cs.steeringAngleDeg = False, 5., 0.
        self.requester = tbt.TbtBlinker(self.path, self.cancel)
        self.assertEqual(self.request(20. if change == 'far' else 3.)['action'], 'right')
        req = self.request(0., code=-1, now=100.1)
        if change == 'far':
          self.assertEqual(req['action'], 'off')
          continue
        self.assertEqual(req['action'], 'right')
        if change == 'stop':
          self.cs.standstill, self.cs.vEgo = True, 0.
        self.cs.steeringAngleDeg = 40. if change == 'opposite' else -45.
        self.requester.update(102.11 if change == 'late' else 100.2, 12 if change == 'conflict' else -1,
                              10., 2.01 if change == 'stale' else .1, self.cs, True)
        self.assertEqual(sender.read_json(self.path)['action'], 'off')

  def test_stalk_gap_does_not_renew_lease_or_cancel_confirmed_turn(self):
    self.cs.standstill, self.cs.vEgo, self.cs.steeringAngleDeg = False, 4., -208.
    tx = sender.BlinkerTestSender(self.path, Path(self.temp.name)/'status.json', self.cancel, tbt=True)
    first = self.request(1.)
    self.assertEqual(tx.update(100., self.cs, self.cc, True), 0)
    self.assertEqual(tx.update(100.02, self.cs, self.cc, True), 4)
    self.cs.blinkerStalkValid = False
    self.assertIsNone(tx.update(100.08, self.cs, self.cc, True))
    self.assertEqual(self.request(0., now=100.1), first)
    self.cs.blinkerStalkValid = True
    self.assertEqual(tx.update(100.14, self.cs, self.cc, True), 4)
    resumed = self.request(236., now=100.2)
    self.assertEqual((resumed['id'], resumed['deadline'], resumed['action']), (first['id'], 115., 'right'))

  def test_stalk_recovery_too_late_does_not_restart_turn(self):
    self.cs.standstill, self.cs.vEgo, self.cs.steeringAngleDeg = False, 4., -100.
    first = self.request(4.)
    self.cs.blinkerStalkValid = False
    self.assertEqual(self.request(3., now=100.1), first)
    self.cs.blinkerStalkValid = True
    for now in (100.3, 100.4):
      self.assertEqual(self.request(2., now=now)['action'], 'off')

  def test_stalk_gap_cannot_bypass_cancellation_or_guards(self):
    self.cs.standstill, self.cs.vEgo = False, 4.
    for change in ('timeout', 'lever', 'can', 'cancel', 'stock', 'approach', 'expired', 'disabled', 'hazards'):
      with self.subTest(change=change):
        self.cs.canValid = self.cs.blinkerStalkValid = True
        self.cs.rightBlinkerStalk = self.cs.leftBlinker = self.cs.rightBlinker = False
        self.cs.steeringAngleDeg = 0. if change == 'approach' else 90.
        self.requester = tbt.TbtBlinker(self.path, self.cancel)
        tx = sender.BlinkerTestSender(self.path, Path(self.temp.name)/'status.json', self.cancel, tbt=True)
        first = self.request(5., code=12)
        self.assertEqual(tx.update(100., self.cs, self.cc, True), 0)
        self.assertEqual(tx.update(100.02, self.cs, self.cc, True), 3)
        self.cs.blinkerStalkValid = False
        if change != 'approach':
          self.assertIsNone(tx.update(100.3 if change == 'expired' else 100.08, self.cs, self.cc, True))
        if change == 'cancel':
          sender.write_json(self.cancel, {'id': first['id']})
        self.cs.rightBlinkerStalk = change == 'lever'
        self.cs.canValid = change != 'can'
        self.cs.leftBlinker = self.cs.rightBlinker = change == 'hazards'
        self.cs.blinkerStalkValid = change in ('timeout', 'expired')
        now = {'timeout': 100.25, 'expired': 100.36}.get(change, 100.1)
        self.assertEqual(tx.update(now, self.cs, self.cc, True, stock_spas_active=change == 'stock',
                                   source_enabled=change != 'disabled'), 0)
        self.assertEqual(tx.blocked_id, first['id'])
        self.cs.blinkerStalkValid = True
        self.assertEqual(tx.update(now+.02, self.cs, self.cc, True), 0)

  def test_handoff_does_not_bypass_limits(self):
    for change in ('age', 'lever', 'speed', 'finish', 'deadline', 'disabled', 'can'):
      with self.subTest(change=change):
        self.cs.standstill, self.cs.vEgo, self.cs.steeringAngleDeg = False, 50./3.6, 80.
        self.cs.leftBlinkerStalk, self.cs.canValid = False, True
        self.requester = tbt.TbtBlinker(self.path, self.cancel)
        self.assertEqual(self.request(8., code=12)['action'], 'left')
        start = 114.8 if change == 'deadline' else 100.1
        self.assertEqual(self.request(50., now=start, code=0)['action'], 'left')
        self.cs.leftBlinkerStalk = change == 'lever'
        self.cs.canValid = change != 'can'
        if change == 'speed':
          self.cs.vEgo += .01
        now = {'finish':105.1, 'deadline':115.}.get(change, 100.2)
        self.requester.update(now, 0, 50., 2.01 if change == 'age' else .1, self.cs, change != 'disabled')
        self.assertEqual(sender.read_json(self.path)['action'], 'off')

  def test_tbt_limit_does_not_expand_manual_button_limit(self):
    self.cs.standstill, self.cs.vEgo = False, 50./3.6
    self.assertTrue(sender.moving_speed_ok(self.cs))
    self.assertNotEqual(sender.conditions(self.cs, allow_moving=True), 'ok')
    self.assertEqual(sender.conditions(self.cs, allow_moving=True, moving_road_test=True), 'ok')
    self.cs.vEgo += .01
    self.assertFalse(sender.moving_speed_ok(self.cs))

  def test_wait_refreshes_past_ten_seconds_without_brake_and_expires_at_two_minutes(self):
    self.request()
    self.assertEqual(self.request(now=111.)['action'], 'right')
    req = self.request(now=220.)
    self.assertEqual(req['action'], 'off')

  def test_door_belt_and_gas_still_interrupt_sender(self):
    self.request()
    for field in ('doorOpen', 'seatbeltUnlatched', 'gasPressed'):
      tx = sender.BlinkerTestSender(self.path, Path(self.temp.name)/'status.json', self.cancel, tbt=True)
      self.assertEqual(tx.update(100., self.cs, self.cc, True), 0)
      self.assertEqual(tx.update(100.02, self.cs, self.cc, True), 4)
      setattr(self.cs,field,True)
      self.assertEqual(tx.update(100.04, self.cs, self.cc, True), 0)
      setattr(self.cs,field,False)


if __name__ == '__main__':
  unittest.main()
