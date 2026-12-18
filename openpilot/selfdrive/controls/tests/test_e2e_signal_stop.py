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
  def model_tick(self, i, *, red=False, green=True, stop=False, accel=.05, enabled=True,
                 distance=55., lateral=0., near=.4, current=0., stationary=False):
    action = NS(shouldStop=red or stop, desiredAcceleration=accel, launchAcceleration=current)
    x, v = [0.]*33, [0.]*33
    if not red:
      x[16], x[-1] = 2., distance
      v[11], v[16], v[-1] = near, 2., 9.
    model = NS(position=NS(x=x, y=[lateral]*33), velocity=NS(x=v), action=action)
    return self.helper.model_update(i*.05, model, accel, enabled=enabled, red_stop=red,
                                    green=green and not red, should_stop=stop or red, stationary=stationary)

  def test_filter_lag_only_with_continuous_current_agreement(self):
    self.arm_model()
    def frame(i, current, **kw):
      return self.model_tick(i, accel=-.02, stationary=True, current=current, **kw)
    for i in range(21, 27):
      self.assertEqual(frame(i, 0.), -.02)
    for i, current in enumerate((.1, .1, 0., .1, math.nan, .1, .1), 27):
      self.assertEqual(frame(i, current), -.02)
    self.assertAlmostEqual(frame(34, .04), .04)
    self.assertAlmostEqual(frame(35, .4), .055)
    self.assertEqual(frame(36, 0.), -.02)
    for i in range(37, 45):
      self.assertEqual(frame(i, .2), -.02)
    self.arm_model()
    for i in range(21, 36):
      frame(i, .2)
    self.assertEqual(frame(37, .2, stop=True), -.02)
    self.assertEqual(frame(38, .2, green=False), -.02)

  def arm_model(self):
    self.helper = SignalLaunchAssist()
    for i in range(21):
      self.assertEqual(self.model_tick(i, red=True, accel=-.08), -.08)

  def test_model_release_requires_stopped_history_and_positive_action(self):
    self.helper = SignalLaunchAssist()
    for i in range(30):
      self.assertEqual(self.model_tick(i), .05)
    self.arm_model()
    for i in range(21, 27):
      self.assertEqual(self.model_tick(i, green=False, stop=True), .05)
    for i in range(27, 43):
      self.assertEqual(self.model_tick(i, accel=-.02), -.02)
    for i in range(43, 51):
      self.assertAlmostEqual(self.model_tick(i), min(.45, .05 + .075*(i-42)))

  def test_first_eligible_frame_requires_confirmed_path_and_positive_action(self):
    self.arm_model()
    for i in range(21, 25):
      self.assertEqual(self.model_tick(i, accel=.08), .08)
    self.assertEqual(self.model_tick(25, accel=0.), 0.)
    self.assertEqual(self.model_tick(26, accel=.08), .08)
    self.arm_model()
    for i in range(21, 26):
      self.assertEqual(self.model_tick(i, accel=0.), 0.)
    self.assertEqual(self.model_tick(26, accel=-.001), -.001)
    self.assertAlmostEqual(self.model_tick(27, accel=.08), .155)
    self.assertAlmostEqual(self.model_tick(28, accel=.01), .16)
    self.assertEqual(self.model_tick(29, stop=True), .05)
    self.assertEqual(self.model_tick(30), .05)

  def test_stationary_launch_hands_off_on_motion(self):
    self.arm_model()
    for i in range(21, 51):
      result = self.model_tick(i, stationary=True, current=.03)
    self.assertAlmostEqual(result, .45)
    self.assertEqual(self.model_tick(51, stationary=False), .05)
    self.assertIsNone(self.helper.move_since)
    for i in range(52, 65):
      self.assertEqual(self.model_tick(i, stationary=True, current=.03), .05)

  def test_continuous_stationary_launch_and_reconfirmation(self):
    for veto in (dict(stop=True), dict(green=False), dict(distance=32.), dict(enabled=False),
                 dict(stationary=False), dict(accel=-.01), dict(current=math.nan)):
      self.arm_model()
      def tick(i, **kw):
        return self.model_tick(i, **dict(dict(current=.02, stationary=True), **kw))
      for i in range(21, 61):
        result = tick(i)
        if i >= 31:
          self.assertAlmostEqual(result, .45)
      self.assertEqual(tick(61, current=0.), .05)
      self.assertIsNotNone(self.helper.move_since)
      for i in range(62, 66):
        self.assertEqual(tick(i), .05)
      self.assertAlmostEqual(tick(66), .125)
      self.assertEqual(tick(67, current=0.), .05)
      self.assertEqual(tick(68, **veto), veto.get('accel', .05))
      for i in range(69, 82):
        self.assertEqual(tick(i), .05)

  def test_model_abort_does_not_relaunch(self):
    for veto in (dict(green=False), dict(stop=True), dict(enabled=False), dict(distance=12.),
                 dict(lateral=1.2), dict(near=0.), dict(near=math.nan), dict(accel=-.05)):
      with self.subTest(veto=veto):
        self.arm_model()
        for i in range(21, 34):
          result = self.model_tick(i)
        self.assertAlmostEqual(result, .45)
        self.assertEqual(self.model_tick(34, **veto), veto.get('accel', .05))
        for i in range(35, 50):
          self.assertEqual(self.model_tick(i), .05)

  def test_model_confirmation_counts_predictions_despite_publish_jitter(self):
    self.arm_model()
    for i in (21, 22, 23, 24):
      self.assertEqual(self.model_tick(i), .05)
    self.assertGreater(self.model_tick(24.96), .05)
    self.arm_model()
    for i in (21, 23, 25, 27):
      self.assertEqual(self.model_tick(i), .05)
    self.assertGreater(self.model_tick(28), .05)

  def test_model_stale_duplicate_and_expired(self):
    for frame in (20, 25):
      self.arm_model()
      for i in range(frame, frame+15):
        self.assertEqual(self.model_tick(i), .05)
    self.arm_model()
    for i in range(21, 102):
      self.model_tick(i)
    self.assertEqual(self.model_tick(102), .05)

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
