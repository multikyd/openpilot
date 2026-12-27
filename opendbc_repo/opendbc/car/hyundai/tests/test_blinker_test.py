import copy
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from opendbc.car.hyundai import blinker_test as m

def vehicle():
 return NS(canValid=True, gearShifter='drive', standstill=True, vEgo=0., brakePressed=True,
           gasPressed=False, doorOpen=False, seatbeltUnlatched=False, leftBlinker=False,rightBlinker=False)
def control(): return NS(enabled=False,latActive=False,longActive=False)

class SignalSelectionTest(unittest.TestCase):
  def setUp(self):
    self.flags = dict(NavTurnSignalExperiment=False, AutomaticOvertakeEnabled=False, MovingBlinkerRoadTest=False)
    self.params = NS(get_bool=self.flags.__getitem__)
    self.app = NS(clear_frames=0, has_request=lambda now: False)
    self.passing = NS(clear_frames=0, has_request=lambda now: True)
    self.nav = NS(clear_frames=0)

  def select(self, current=None, stationary=False):
    return m.select_signal(self.params, 100., stationary, current or self.app, self.app, self.passing, self.nav)

  def test_independent_sources(self):
    for tbt in (False, True):
      for auto in (False, True):
        for road in (False, True):
          self.flags.update(NavTurnSignalExperiment=tbt, AutomaticOvertakeEnabled=auto, MovingBlinkerRoadTest=road)
          with self.subTest(tbt=tbt, auto=auto, road=road):
            for stalk in (False, True):
              for supported in (False, True):
                self.assertEqual(m.moving_signal_requested(self.params, stalk_present=stalk, overtake_supported=supported),
                                 stalk and (tbt or (supported and auto and road)))
            sender, enabled = self.select()
            self.assertIs(sender, self.passing if auto and road else self.nav)
            self.assertEqual(enabled, tbt or (auto and road))
            self.passing.has_request = lambda now: False
            self.assertEqual(self.select(), (self.nav, tbt))
            self.passing.has_request = lambda now: True

  def test_overtake_only_does_not_enable_moving_button(self):
    self.flags.update(AutomaticOvertakeEnabled=True, MovingBlinkerRoadTest=True)
    self.app.has_request = lambda now: True
    self.assertIs(self.select()[0], self.passing)
    self.assertIs(self.select(stationary=True)[0], self.app)
    self.flags['NavTurnSignalExperiment'] = True
    self.assertIs(self.select()[0], self.app)

  def test_disabled_owner_releases_before_handover(self):
    self.flags.update(AutomaticOvertakeEnabled=True, MovingBlinkerRoadTest=True)
    self.nav.clear_frames = 1
    self.assertEqual(self.select(self.nav), (self.nav, False))
    self.nav.clear_frames = 0
    self.assertEqual(self.select(self.nav), (self.passing, True))
    self.passing.clear_frames = 1
    self.flags.update(AutomaticOvertakeEnabled=False, NavTurnSignalExperiment=True)
    self.assertEqual(self.select(self.passing), (self.passing, False))
    self.passing.clear_frames = 0
    self.assertEqual(self.select(self.passing), (self.nav, True))

  def test_disable_cancels_lease_with_neutral_only(self):
    with tempfile.TemporaryDirectory() as tmp:
      base = Path(tmp)
      sender = m.BlinkerTestSender(base/'request', base/'status', base/'cancel', allow_moving=True, moving_road_test=True)
      cs = vehicle()
      cs.standstill, cs.vEgo = False, 25.
      cs.blinkerStalkSupported = cs.blinkerStalkValid = True
      cs.leftBlinkerStalk = cs.rightBlinkerStalk = False
      m.write_json(base/'request', dict(action='left', id='one', start=100., deadline=110., expires=100.6))
      self.assertEqual(sender.update(100., cs, control(), True), 0)
      self.assertEqual(sender.update(100.02, cs, control(), True), 3)
      for tick in range(10):
        self.assertEqual(sender.update(100.04 + tick * .02, cs, control(), True, source_enabled=False), 0)
      self.assertIsNone(sender.update(100.26, cs, control(), True))


class SpasPollClockTest(unittest.TestCase):
  def test_late_tick_does_not_permanently_shift_phase(self):
    clock = m.SpasPollClock()
    ticks = [0, 10, 23, 30, 41, 50, 60, 70, 80]
    self.assertEqual([t for t in ticks if clock.poll(t * 1_000_000)], [0, 23, 41, 60, 80])

  def test_no_catchup_after_stall_or_clock_reset(self):
    clock = m.SpasPollClock()
    ticks = [0, 20, 118, 118, 120, 130, 138, 0, 1, 17, 20]
    self.assertEqual([t for t in ticks if clock.poll(t * 1_000_000)], [0, 20, 118, 138, 0, 20])

  def test_minimum_spacing_and_no_rate_drift(self):
    clock = m.SpasPollClock()
    ticks = [t for t in range(1001) if clock.poll(t * 1_000_000)]
    self.assertEqual(len(ticks), 51)
    self.assertTrue(all(b - a >= 18 for a, b in zip(ticks, ticks[1:])))


class SenderTest(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory()
  self.path=Path(self.tmp.name)/'request';self.status=Path(self.tmp.name)/'status'
  self.sender=m.BlinkerTestSender(self.path,self.status);self.cs=vehicle();self.cc=control()
  self.now=100.;self.req={'id':'test1','start':100.,'expires':100.65,'deadline':103.,'action':'left'}
  self.write()
  self.assertEqual(self.sender.update(self.now,self.cs,self.cc,True),0)
 def tearDown(self): self.tmp.cleanup()
 def write(self): m.write_json(self.path,self.req)
 def update(self, **kwargs): return self.sender.update(self.now,self.cs,self.cc,True,**kwargs)
 def test_left_right_p_d(self):
  for gear in ('park','drive'):
   self.cs.gearShifter=gear
   self.assertEqual(self.update(),3)
   self.req['action']='right';self.write();self.assertEqual(self.update(),4)
   self.req['action']='left';self.write()
 def tick(self, tick, on=False, **kw):
  self.now = 100. + tick * .02
  self.req.update(expires=min(self.now + .3, 110.), deadline=110.)
  self.write()
  return self.update(raw_lamps=(on, False), **kw)

 def test_repeat_pause_and_original_deadline(self):
  from unittest.mock import patch
  with patch.object(m.random, 'uniform', side_effect=[.10, .15] * 6) as draw:
   self.assertEqual(self.tick(1), 3)
   self.assertIsNone(self.tick(51))
   self.assertIsNone(self.tick(55))
   self.assertEqual(self.tick(56), 3)
   self.assertIsNone(self.tick(106))
   self.assertIsNone(self.tick(113))
   self.assertEqual(self.tick(114), 3)
   self.assertEqual(draw.call_count, 2)
   draw.assert_called_with(.10, .15)
   for i in range(115, 500):
    self.tick(i)
   self.assertEqual(self.tick(500), 0)
   self.assertEqual(self.sender.reason, 'expired')

 def test_normal_variation_and_irregular_pulses(self):
  for i in range(1, 175):
   on = any(start <= i < start+20 for start in (2, 41, 82, 110, 150))
   self.assertEqual(self.tick(i, on), 3)
  self.assertEqual(self.tick(175, True), 3)
  self.assertEqual(self.tick(185), 3)
  self.assertEqual(self.tick(200, True), 3)
  self.assertIsNone(self.tick(210))

 def test_balanced_cycles_and_boundary_jitter(self):
  c = m.LampCadence()
  self.assertFalse(c.pause(0., False))
  now = .02
  for lit, dark in ((.4, .4), (.34, .46), (.46, .34), (.43, .43), (.37, .37)):
   self.assertFalse(c.pause(now, True))
   self.assertFalse(c.pause(now+lit, False))
   now += lit+dark
  self.assertFalse(c.pause(now, True))
  self.assertEqual(c.outliers, 0)

 def test_uneven_halves_with_regular_period_and_slow_cycles(self):
  from unittest.mock import patch
  for lit, dark in ((.30, .50), (.50, .30), (.44, .44), (.36, .36)):
   c = m.LampCadence()
   c.pause(0., False)
   with patch.object(m.random, 'uniform', return_value=.125) as draw:
    for i in range(3):
     now = .02 + i*(lit+dark)
     self.assertFalse(c.pause(now, True))
     self.assertEqual(c.pause(now+lit, False), i == 2)
    self.assertTrue(c.pause(now+lit+.12, False))
    self.assertFalse(c.pause(now+lit+.14, False))
    draw.assert_called_once_with(.10, .15)

 def test_feedback_loss_and_release_during_pause(self):
  self.tick(1)
  self.assertIsNone(self.tick(51))
  self.req['action'] = 'stop'
  self.assertEqual(self.tick(52), 0)
  self.req['action'] = 'left'
  self.assertEqual(self.tick(70), 0)
  self.assertEqual(self.sender.reason, 'request_cancelled')

 def test_stale_feedback_blocks_instead_of_retrying(self):
  self.assertEqual(self.tick(1, lamp_fresh=False), 0)
  self.assertEqual(self.tick(2), 0)
  self.assertEqual(self.sender.reason, 'lamp_feedback_stale')

 def test_first_packet_is_neutral(self):
  sender=m.BlinkerTestSender(self.path,self.status);self.assertEqual(sender.update(self.now,self.cs,self.cc,True),0)
  self.assertEqual(sender.update(self.now,self.cs,self.cc,True),3)
 def test_no_request_no_unsolicited_zero(self):
  self.sender=m.BlinkerTestSender(self.path,self.status)
  self.path.unlink();self.assertIsNone(self.update())
 def test_ipedal_stop_without_brake(self):
  self.cs.brakePressed = False
  self.cs.gasPressed = True
  self.assertEqual(self.update(),3)

 def test_release_ten_neutral_packets(self):
  self.assertEqual(self.update(),3)
  self.req['action']='stop';self.write()
  for _ in range(10): self.assertEqual(self.update(),0)
  self.assertIsNone(self.update())
 def test_disconnect_expires(self):
  self.assertEqual(self.update(),3);self.now=100.651;self.assertEqual(self.update(),0)
 def test_cannot_revive_expired_press(self):
  self.update();self.now=100.651;self.update()
  self.req['expires']=101.2;self.write();self.assertEqual(self.update(),0)
 def test_new_press_after_cancel(self):
  self.update();self.req['action']='stop';self.write();self.update()
  self.req.update(id='test2',action='right');self.write();self.assertEqual(self.update(),0);self.assertEqual(self.update(),4)
 def test_three_second_cutoff(self):
  self.update();self.now=103.;self.req['expires']=103.;self.write();self.assertEqual(self.update(),0)
 def test_all_vehicle_conditions_interrupt(self):
  changes={'canValid':False,'gearShifter':'reverse','standstill':False,'vEgo':40 / 3.6 + .01,
           'doorOpen':True,'seatbeltUnlatched':True}
  for field,value in changes.items():
   self.sender=m.BlinkerTestSender(self.path,self.status);self.cs=vehicle();self.assertEqual(self.update(),0);self.assertEqual(self.update(),3)
   setattr(self.cs,field,value);self.assertEqual(self.update(),0,field)
 def test_automation_does_not_interrupt_app_test(self):
  for field in ('enabled','latActive','longActive'):
   self.sender=m.BlinkerTestSender(self.path,self.status);self.cc=control();self.assertEqual(self.update(),0);self.assertEqual(self.update(),3)
   setattr(self.cc,field,True);self.assertEqual(self.update(),3)
 def test_unknown_gears_and_nan(self):
  for gear in ('reverse','neutral','unknown'):
   self.cs.gearShifter=gear;self.assertNotEqual(m.conditions(self.cs),'ok')
  self.cs.gearShifter='drive';self.cs.vEgo=float('nan');self.assertNotEqual(m.conditions(self.cs),'ok')
 def test_no_other_vehicle_or_bus(self):
  self.sender=m.BlinkerTestSender(self.path,self.status)
  self.assertIsNone(self.sender.update(self.now,self.cs,self.cc,False))
 def test_opposite_signal_interrupts(self):
  self.assertEqual(self.update(),3);self.cs.rightBlinker=True;self.assertEqual(self.update(),0)
 def test_stock_parking_blocks(self):
  self.sender=m.BlinkerTestSender(self.path,self.status)
  self.assertIsNone(self.update(stock_spas_active=True))
 def test_invalid_json_and_types(self):
  for raw in ('null','[]','42','"value"','{bad','x'*8192):
   self.path.write_text(raw);self.assertEqual(m.read_json(self.path),{})
 def test_malformed_times(self):
  for field,value in (('start',101.),('expires',105.),('deadline',104.),('expires','nan'),('expires',None)):
   req=copy.deepcopy(self.req);req[field]=value;self.path.write_text(json.dumps(req))
   sender=m.BlinkerTestSender(self.path,self.status)
   self.assertIsNone(sender.update(self.now,self.cs,self.cc,True))
 def test_telemetry_failure_does_not_crash(self):
  self.sender.status_path=Path(self.tmp.name)/'absent'/'status';self.assertEqual(self.update(),3)

if __name__ == '__main__': unittest.main()
