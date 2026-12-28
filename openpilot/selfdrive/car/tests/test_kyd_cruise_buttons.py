import unittest
from unittest.mock import patch
from types import SimpleNamespace as NS

from openpilot.selfdrive.car.cruise import ButtonType, VCruiseHelper


class TestKydCruiseButtons(unittest.TestCase):
  def setUp(self):
    params = dict(CruiseButtonBasicStep=10, CruiseButtonExtendedStep=10, RoadLimitOffsetKph=10,
                  SpeedLimitSetpointPolicy=-1, EnforcementTargetPct=100)
    self.helper = VCruiseHelper(NS(pcmCruise=False), kyd_params=NS(get=lambda key: params.get(key, 0)))
    self.cs = NS(cruiseState=NS(standstill=False, enabled=True), brakePressed=False)
    self.control = NS(enabled=True)

  def tick(self, speed, pressed=None, button=ButtonType.accelCruise):
    self.cs.buttonEvents = [] if pressed is None else [NS(type=button, pressed=pressed)]
    return self.helper._dispatch_kyd_switch(self.cs, self.control, speed)

  def tap(self, speed):
    self.assertEqual(self.tick(speed, True), speed)
    return self.tick(speed, False)

  def configure_gap(self):
    self.helper.CP.openpilotLongitudinalControl = True
    self.params = dict(MaxFollowingPersonality=4, LongitudinalPersonality=2, DrivingProfile=1)
    self.helper._kyd_params = NS(get=lambda key, **kw: self.params[key], put=self.params.__setitem__)
    self.clock = self.enterContext(patch('openpilot.selfdrive.car.cruise.time.monotonic', return_value=1.))

  def gap_tap(self, now):
    self.clock.return_value = now
    self.tick(80, True, ButtonType.gapAdjustCruise)
    self.tick(80, False, ButtonType.gapAdjustCruise)

  def test_gap_double_toggle_does_not_cycle_distance(self):
    self.configure_gap()
    for now, expected in ((1., True), (2., False)):
      self.gap_tap(now)
      self.assertEqual(self.params['LongitudinalPersonality'], 2)
      self.gap_tap(now+.2)
      self.assertEqual(self.helper._e2e_requested, expected)
      self.assertEqual(self.params['LongitudinalPersonality'], 2)

  def test_lfa_gap_replay_does_not_arm_longitudinal(self):
    self.configure_gap()
    self.control.enabled = False
    self.cs.gasPressed = True
    self.tick(80, True, ButtonType.lfaButton)
    self.tick(80, False, ButtonType.lfaButton)
    for first, second, release, expected in ((88.306, 88.404, 88.527, 1), (92.164, 92.247, 92.383, 0),
                                             (94.328, 94.405, 94.543, 1)):
      self.gap_tap(first)
      self.clock.return_value = second
      self.tick(80, True, ButtonType.gapAdjustCruise)
      self.clock.return_value = first+.21
      self.tick(80)
      self.clock.return_value = release
      self.tick(80, False, ButtonType.gapAdjustCruise)
      self.helper.publish_kyd_state(self.cs, NS(enableSpeedTF=1))
      self.assertTrue(self.cs.latEnabled)
      self.assertEqual(self.cs.e2eMode, expected)
      self.assertEqual(self.cs.e2eRequested, bool(expected))
      self.assertEqual(self.params['LongitudinalPersonality'], 2)
      self.assertEqual(self.cs.activateCruise, 0)
    self.control.enabled = True
    self.tick(80)
    self.helper.publish_kyd_state(self.cs, NS(enableSpeedTF=1))
    self.assertEqual(self.cs.e2eMode, 0)

  def test_lfa_without_long_support_and_second_hold(self):
    self.configure_gap()
    self.control.enabled = self.helper.CP.openpilotLongitudinalControl = False
    self.helper._steering_assist_requested = True
    self.gap_tap(1.)
    self.gap_tap(1.1)
    self.helper.publish_kyd_state(self.cs, NS(enableSpeedTF=1))
    self.assertEqual(self.cs.e2eMode, 1)
    self.gap_tap(2.)
    self.clock.return_value = 2.1
    self.tick(80, True, ButtonType.gapAdjustCruise)
    for i in range(80):
      self.clock.return_value += .01
      self.tick(80)
    self.tick(80, False, ButtonType.gapAdjustCruise)
    self.assertTrue(self.helper._lfa_e2e)
    self.assertEqual(self.params['DrivingProfile'], 2)
    self.assertEqual(self.params['LongitudinalPersonality'], 1)

  def test_auto_gap_preserves_normal_mode_and_tracks_ui_selection(self):
    self.configure_gap()
    self.helper._kyd_params = NS(get=lambda key, **kw: self.params.get(key, 0), put=self.params.__setitem__)
    self.params['LongitudinalPersonality'] = 0
    self.helper._cycle_gap()
    self.assertEqual(self.params['LongitudinalPersonality'], 3)
    for speed_mode in (-1, 0, 1):
      self.helper.publish_kyd_state(self.cs, NS(enableSpeedTF=speed_mode, personality=1))
      self.assertEqual(self.cs.cruiseGap, 4)
      self.assertFalse(self.cs.e2eRequested)
    for saved, bars in ((1, 2), (3, 4), (99, 2), (-1, 2)):
      self.params['LongitudinalPersonality'] = saved
      self.helper._read_kyd_settings(1.)
      self.helper.publish_kyd_state(self.cs, NS(enableSpeedTF=0))
      self.assertEqual(self.cs.cruiseGap, bars)
      self.assertFalse(self.cs.e2eRequested)

  def test_gap_double_preserves_all_four_levels(self):
    self.configure_gap()
    for gap in range(4):
      self.params['LongitudinalPersonality'] = gap
      self.helper._following_bars = gap + 1
      self.gap_tap(1. + gap)
      self.gap_tap(1.19 + gap)
      self.clock.return_value = 1.7 + gap
      self.tick(80)
      self.assertEqual(self.params['LongitudinalPersonality'], gap)
      self.assertEqual(self.helper._following_bars, gap + 1)
      self.assertEqual(self.helper._e2e_requested, gap % 2 == 0)

  def test_always_e2e_and_return_to_manual(self):
    self.configure_gap()
    self.helper._kyd_params = NS(get=lambda key, **kw: self.params.get(key, 0), put=self.params.__setitem__)
    self.gap_tap(1.)
    self.params['E2EAlwaysOn'] = True
    self.helper._read_kyd_settings(1.)
    self.assertTrue(self.helper._e2e_requested)
    self.assertIsNone(self.helper._gap_deadline)
    self.gap_tap(2.)
    self.gap_tap(2.2)
    self.assertEqual(self.params['LongitudinalPersonality'], 0)
    self.assertTrue(self.helper._e2e_requested)
    self.params['E2EAlwaysOn'] = False
    self.helper._read_kyd_settings(1.)
    self.assertFalse(self.helper._e2e_requested)
    self.gap_tap(3.)
    self.gap_tap(3.2)
    self.helper._read_kyd_settings(1.)
    self.assertTrue(self.helper._e2e_requested)
    self.assertEqual(self.params['LongitudinalPersonality'], 0)

  def test_selected_mode_published_only_on_request(self):
    self.configure_gap()
    self.helper._kyd_params = NS(get=lambda key, **kw: self.params.get(key, 0))
    for mode in (1, 2, 3):
      for always in (True, False):
        self.params.update(E2EMode=mode, E2EAlwaysOn=always)
        self.helper._read_kyd_settings(1.)
        self.helper.publish_kyd_state(self.cs, NS(enableSpeedTF=1))
        self.assertEqual(self.cs.e2eMode, mode if always else 0)

  def test_gap_separated_taps(self):
    self.configure_gap()
    self.gap_tap(1.)
    self.gap_tap(1.21)
    self.assertEqual(self.params['LongitudinalPersonality'], 1)
    self.clock.return_value = 1.42
    self.tick(80)
    self.assertEqual(self.params['LongitudinalPersonality'], 0)
    self.assertFalse(self.helper._e2e_requested)

  def test_gap_hold_preserves_profile_switch(self):
    self.configure_gap()
    self.tick(80, True, ButtonType.gapAdjustCruise)
    for _ in range(80):
      self.tick(80)
    self.tick(80, False, ButtonType.gapAdjustCruise)
    self.assertEqual(self.params['DrivingProfile'], 2)
    self.assertIsNone(self.helper._gap_deadline)
    self.assertFalse(self.helper._e2e_requested)

  def test_short_res_uses_set_speed_and_stops_at_boundary(self):
    speed = 20
    for expected in (30, 35, 40, 45, 50, 60):
      speed = self.tap(speed)
      self.assertEqual(speed, expected)
    self.assertEqual(self.tap(48), 50)
    self.assertEqual(self.tap(32), 37)

  def test_res_does_not_add_the_road_offset_twice(self):
    self.helper._nav_limit_kph = 30
    self.helper._observed_limit_kph = 60
    speed = self.helper._follow_changed_road_limit(self.cs, self.control, 70, True)
    self.assertEqual(speed, 40)
    self.assertEqual(self.tap(speed), 45)
    self.helper._limit_offset_kph = 20
    self.assertEqual(self.tap(40), 45)
    self.assertEqual(self.tap(60), 70)
    self.helper._button_step = 2
    self.assertEqual(self.tap(40), 42)

  def test_resume_and_hold_do_not_increment_on_release(self):
    self.cs.cruiseState.standstill = True
    self.assertEqual(self.tap(40), 40)
    self.cs.cruiseState.standstill = False
    self.helper._resume_pending = True
    self.assertEqual(self.tap(40), 40)
    self.helper._resume_pending = False
    self.helper._brake_hold_stage = 1
    self.assertEqual(self.tap(40), 40)
    self.control.enabled = False
    self.assertEqual(self.tap(40), 40)

  def test_hold_and_navigation_go_keep_their_separate_behavior(self):
    speed = self.tick(40, True)
    for _ in range(40):
      speed = self.tick(speed)
    self.assertEqual(speed, 50)
    self.assertEqual(self.tick(speed, False), 50)
    self.helper._nav_command = (1, 'CRUISE', 'GO')
    self.assertEqual(self.tick(40), 50)
    self.tick(40, True)
    self.helper._nav_command = (2, 'CRUISE', 'STOP')
    self.assertEqual(self.tick(40, False), 5)

  def test_set_and_imperial_buttons_do_not_use_half_steps(self):
    self.assertEqual(self.tick(40, True, ButtonType.decelCruise), 40)
    self.assertEqual(self.tick(40, False, ButtonType.decelCruise), 30)
    self.helper._metric_buttons = False
    self.assertEqual(self.tap(40), 50)
    self.helper._limit_offset_kph = 0
    self.assertAlmostEqual(self.tap(40), 40 + 10 * 1.609344)
