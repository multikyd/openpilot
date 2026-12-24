from functools import partial
from types import SimpleNamespace as NS

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState, long_control_state_trans


class TestLongControlStateTransition(OpenpilotTestCase):

  def transition(self, *, speed=0., accel=0., distance=None):
    cp = NS(startingState=False, vEgoStarting=.5)
    radar = NS(leadOne=NS(present=distance is not None, dRel=distance))
    return partial(long_control_state_trans, cp, v_ego=speed, a_ego=accel, stopping_accel=0., radarState=radar)

  def test_crawl_handoff(self):
    transition = self.transition(speed=.265, accel=-.401, distance=2.65)
    for requested, expected in ((False, LongCtrlState.pid), (True, LongCtrlState.stopping)):
      assert transition(True, LongCtrlState.pid, should_stop=requested, brake_pressed=False, cruise_standstill=False) == expected

  def test_stay_stopped(self):
    transition = self.transition()
    active = True
    current_state = LongCtrlState.stopping
    next_state = transition(active, current_state,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = transition(active, current_state,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = transition(active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = transition(active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid
    active = False
    next_state = transition(active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.off

  def test_engage(self):
    transition = self.transition()
    active = True
    current_state = LongCtrlState.off
    next_state = transition(active, current_state,
                             should_stop=True, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = transition(active, current_state,
                             should_stop=False, brake_pressed=True, cruise_standstill=False)
    assert next_state == LongCtrlState.stopping
    next_state = transition(active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=True)
    assert next_state == LongCtrlState.stopping
    next_state = transition(active, current_state,
                             should_stop=False, brake_pressed=False, cruise_standstill=False)
    assert next_state == LongCtrlState.pid
