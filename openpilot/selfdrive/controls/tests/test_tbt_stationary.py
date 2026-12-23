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
    check(10, 5, 8.5*10/3.6, 7.5*10/3.6)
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
    for speed, left, right in ((10., 10./3.6*7.5, 10./3.6*6.), (15., 31.25, 25.),
                               (30., 62.5, 40.), (40., 70., 40./3.6*4.)):
      self.cs.vEgo = speed/3.6
      for code, action, boundary in ((12, 'left', left), (16, 'left', left), (13, 'right', right), (19, 'right', right)):
        with self.subTest(speed=speed, code=code):
          self.path.unlink(missing_ok=True)
          self.requester = tbt.TbtBlinker(self.path, self.cancel)
          self.assertEqual(self.request(boundary+.01, code=code), {})
          req = self.request(boundary, code=code)
          self.assertEqual(req['action'], action)
          self.assertEqual(req['deadline'], 110.)

  def test_left_wait_and_moving_to_wait_deadline(self):
    self.assertEqual(self.request(70.01, width=10., code=12), {})
    self.assertEqual(self.request(70., width=10., code=12)['deadline'], 220.)
    self.requester = tbt.TbtBlinker(self.path, self.cancel)
    self.cs.standstill, self.cs.vEgo = False, 15./3.6
    self.assertEqual(self.request(30., code=12)['deadline'], 110.)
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
        self.assertEqual(self.request(4., now=100.5, code=code)['action'], 'off')
        self.assertEqual(tx.update(100.52, self.cs, self.cc, True), 0)
        self.assertEqual(self.request(3., now=100.6, code=code)['action'], 'off')

  def test_wheel_return_requires_recent_samples_and_movement(self):
    self.cs.standstill, self.cs.vEgo = False, 5.
    for t, angle, distance in ((0., -80, 12.), (.1, 0, 10.), (.2, 0, 7.), (.5, 0, 5.)):
      self.cs.steeringAngleDeg = angle
      self.assertEqual(self.request(distance, now=100.+t)['action'], 'right')
    self.cs.standstill, self.cs.vEgo = True, 0.
    self.assertEqual(self.request(4., now=100.6)['action'], 'right')
    self.cs.standstill, self.cs.vEgo = False, 5.
    self.assertEqual(self.request(3., now=100.7)['action'], 'right')
    self.assertEqual(self.request(2., now=100.8)['action'], 'off')

  def test_return_after_navigation_advances_needs_new_car_sample(self):
    self.cs.standstill, self.cs.vEgo = False, 5.
    self.cs.steeringAngleDeg = 90.
    self.request(5., code=12)
    self.cs.steeringAngleDeg = 12.
    for now, sample, expected in ((100.1, 100.1, 'left'), (100.2, 100.1, 'left'), (100.3, 100.3, 'off')):
      self.requester.update(now, 13, 80., .1, self.cs, True, car_sample_time=sample)
      self.assertEqual(sender.read_json(self.path)['action'], expected)

  def test_shallow_turn_keeps_original_confirmation(self):
    self.cs.standstill, self.cs.vEgo = False, 5.
    self.cs.steeringAngleDeg = -35.
    self.request(8.)
    self.cs.steeringAngleDeg = 0.
    for t in (.1, .2, .3, .4):
      self.assertEqual(self.request(5., now=100.+t)['action'], 'right')
    self.assertEqual(self.request(4., now=100.51)['action'], 'off')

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
