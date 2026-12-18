import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
import wave

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.e2e_signal_stop import SignalLaunchAssist, SignalStopFeedback, signal_stop_cushion

EventName = log.OnroadEvent.EventName


class Messages(dict):
  def all_checks(self, services):
    return True


class TestSignalStop(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    path = Path(__file__).parents[1] / 'lib/longitudinal_planner.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == '_publish_signal_stop')
    scope = dict(math=math, log=log, TrafficState=NS(red=1), XState=NS(e2eStop=3, e2eStopped=5), EventName=EventName)
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), scope)
    cls.publish = staticmethod(scope['_publish_signal_stop'])

  def setUp(self):
    self.planner = NS(e2e_long_active=True, fcw=False, output_should_stop=True, signal_stop_feedback=SignalStopFeedback())
    self.light = NS(source='VISION', movement='straight', operatingMode='NORMAL', straightState=1)
    self.sm = Messages(carState=NS(vEgo=4., leftBlinker=False, rightBlinker=False, steeringAngleDeg=0.),
                       modelV2=NS(action=NS(shouldStop=True)), kisaNavigation=NS(signalDisplay=self.light),
                       radarState=NS(leadOne=NS(present=False), leadTwo=NS(present=False)))
    self.events = []
    self.policy = NS(trafficState=1, xState=3, stop_dist=1., xStop=1.2, soft_hold_active=0, user_stop_distance=-1.,
                     trafficLightDetectMode=2, events=NS(to_msg=lambda: self.events))

  def tick(self, frame, age=0.):
    stamp = (100 + frame)*50000000
    self.sm.logMonoTime = dict(modelV2=stamp, kisaNavigation=stamp-int(age*1e9))
    self.plan = log.LongitudinalPlan.new_message()
    self.publish(self.planner, self.sm, self.policy, self.plan)
    return [e.name.raw for e in self.plan.events if e.warning]

  def test_single_cue_and_conservative_room(self):
    self.events.append(log.OnroadEvent.new_message(name=EventName.signalStopApproach, warning=True))
    self.assertEqual(self.tick(0), [EventName.e2eSignalStop])
    self.policy.stop_dist = 3.
    for i in range(1, 10):
      self.assertFalse(self.tick(i))
      self.assertEqual(self.plan.e2eStopRoom, 0.)
    self.tick(10)
    self.assertEqual(self.plan.e2eStopRoom, 1.)
    self.sm['radarState'].leadTwo.present = True
    self.events.clear()
    self.tick(11)
    self.assertEqual(self.plan.e2eStopRoom, 0.)

  def test_request_alone_is_not_red(self):
    self.policy.xState = 2
    for i in range(12):
      self.assertFalse(self.tick(i, age=.5))
    self.assertEqual(sum(bool(self.tick(i)) for i in range(12, 26)), 1)
    self.assertEqual(self.plan.e2eStopRoom, 0.)

  def test_green_disabled_or_no_clearance(self):
    self.light.straightState = 2
    for i in range(15):
      self.assertFalse(self.tick(i))
    self.light.straightState = 1
    self.planner.e2e_long_active = False
    for i in range(15, 30):
      self.assertFalse(self.tick(i))
    self.assertEqual(self.plan.e2eStopRoom, 0.)

  def test_rearm_after_driving(self):
    feedback = SignalStopFeedback()
    self.assertTrue(feedback.update(0., 3., True, 2., True))
    for i in range(1, 60):
      feedback.update(i*.05, 0., False, 0., False)
    self.assertFalse(feedback.update(3., 2., True, 1., True))
    for i in range(61, 110):
      feedback.update(i*.05, 3., False, 0., False)
    self.assertTrue(feedback.update(5.5, 3., True, 1., True))

  def test_braking_limits(self):
    for speed, room in [(0., 1.), (.2, .2), (.36, 1.), (.3, math.nan)]:
      self.assertEqual(signal_stop_cushion(-.81, -.8, speed, room, .01), -.81)
    self.assertEqual(signal_stop_cushion(-1.5, -.8, .2, 1., .01), -1.5)
    self.assertEqual(signal_stop_cushion(-.408, -.4, .2, 1., .01), -.4)

  def test_voice_asset(self):
    with wave.open(str(Path(__file__).parents[2] / 'assets/sounds/e2e_stop_ko.wav')) as w:
      self.assertEqual((w.getnchannels(), w.getsampwidth(), w.getframerate()), (1, 2, 48000))
      self.assertTrue(any(w.readframes(w.getnframes())))


class TestSignalLaunch(unittest.TestCase):
  def test_only_matching_live_green_eases_the_model_cap(self):
    for source, movement, distance, state, stopped, model_stops, enabled in (
      ('TMAP', 'straight', 22., 2, True, False, True),
      ('MODEL', 'straight', 22., 2, True, False, True),
      ('TMAP', 'left', 22., 2, True, False, True),
      ('TMAP', 'straight', 31., 2, True, False, True),
      ('TMAP', 'straight', 22., 1, True, False, True),
      ('TMAP', 'straight', 22., 2, False, False, True),
      ('TMAP', 'straight', 22., 2, True, True, True),
      ('TMAP', 'straight', 22., 2, True, False, False),
    ):
      assist = SignalLaunchAssist()
      light = NS(source='MODEL', movement='straight', distance=21., operatingMode='NORMAL', straightState=0)
      assist.update(0., light, 0., -.05, enabled=True, signal_stop=stopped, should_stop=True)
      light = NS(source=source, movement=movement, distance=distance, operatingMode='NORMAL', straightState=state)
      for i in range(1, 21):
        result = assist.update(i*.05, light, 0., .05, enabled=enabled, signal_stop=False, should_stop=model_stops)
        if i <= 6:
          self.assertEqual(result, .05)
      expected = .55 if (source, movement, distance, state, stopped, model_stops, enabled) == (
        'TMAP', 'straight', 22., 2, True, False, True) else .05
      self.assertEqual(result, expected)
      self.assertEqual(assist.update(2., light, 0., .05, enabled=True, signal_stop=False, should_stop=False), .05)
