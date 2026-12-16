import unittest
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
