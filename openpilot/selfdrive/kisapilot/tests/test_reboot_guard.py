import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from openpilot.selfdrive.kisapilot import reboot_guard as guard


class Stream(dict):
  def __init__(self):
    super().__init__(deviceState=NS(started=True), selfdriveState=NS(enabled=False, active=False),
                     carControl=NS(enabled=False, latActive=False, longActive=False),
                     carState=NS(canValid=True, cruiseState=NS(enabled=False)),
                     pandaStates=[NS(pandaType='tres', controlsAllowed=False, ignitionCan=False,
                                     ignitionLine=False, safetyModel='noOutput', faults=[])])
    ps = self['pandaStates'][0]
    ps.faultStatus, ps.harnessStatus, ps.heartbeatLost = 'none', 'normal', False
    ps.rxBufferOverflow = ps.spiErrorCount = 0
    for i in range(3):
      setattr(ps, 'canState'+str(i), NS(busOff=False, errorWarning=False, errorPassive=False, busOffCnt=0,
                                     totalErrorCnt=0, totalRxLostCnt=0, totalTxLostCnt=0, canCoreResetCnt=0, totalTxCnt=0,
                                     totalFwdCnt=0, totalRxCnt=0))
    self.valid = dict.fromkeys(self, True)
    self.updated = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, 10_000_000_000)
    self.now = 10.

  def update(self, timeout):
    self.now += .1
    for key in self:
      if self.updated[key]:
        self.logMonoTime[key] = round(self.now*1e9)


class TestReboot(unittest.TestCase):
  def setUp(self):
    self.stream = Stream()
    self.params = Mock()
    self.params.get_bool.return_value = True
    self.feedback = guard.DeviceFeedback.__new__(guard.DeviceFeedback)
    self.feedback.sm = self.stream
    self.restart = Mock()

  def cleared(self):
    with patch.object(guard.time, 'monotonic', side_effect=lambda: self.stream.now + .001):
      return self.feedback.cleared(10., 10., self.params)

  def test_control_feedback(self):
    self.assertTrue(self.cleared())
    for service, key in [('carControl', 'enabled'), ('carControl', 'latActive'), ('carControl', 'longActive'),
                         ('selfdriveState', 'active'), ('selfdriveState', 'enabled')]:
      setattr(self.stream[service], key, True)
      self.assertFalse(self.cleared())
      setattr(self.stream[service], key, False)
    self.stream['carState'].cruiseState.enabled = True
    self.assertFalse(self.cleared())
    self.stream['carState'].cruiseState.enabled = False
    self.stream['carState'].canValid = False
    self.assertFalse(self.cleared())

  def test_manager_rechecks_before_reboot(self):
    g = guard.RebootGuard(self.params, log=Mock(), feedback=self.feedback, sleep=Mock())
    with patch.object(g, 'wait_clear') as check, patch.object(guard.subprocess, 'run') as run:
      check.side_effect = RuntimeError('stale')
      with self.assertRaises(RuntimeError):
        g.reboot()
      self.params.put_bool.assert_not_called()
      check.side_effect = None
      g.reboot()
      self.params.put_bool.assert_called_once_with('DoReboot', True, block=True)
      self.params.get_bool.return_value = False
      with self.assertRaisesRegex(RuntimeError, 'manager did not confirm'):
        g.reboot()
      run.assert_not_called()

  def emergency(self):
    guard.emergency_reboot(Mock(), stream=self.stream, clock=lambda: self.stream.now, restart=self.restart)

  def test_emergency_without_params(self):
    self.emergency()
    self.restart.assert_called_once_with()
    self.assertGreaterEqual(self.stream.now, 12.)

  def test_emergency_requires_live_feedback(self):
    self.stream.updated['pandaStates'] = False
    with self.assertRaises(RuntimeError):
      self.emergency()
    self.restart.assert_not_called()

  def test_ignition_and_outputs(self):
    self.stream['deviceState'].started = False
    self.assertTrue(self.cleared())
    for key, value in [('controlsAllowed', True), ('ignitionLine', True), ('ignitionCan', True),
                       ('pandaType', 'unknown'), ('safetyModel', 'hyundaiCanfd'), ('faults', ['relayMalfunction'])]:
      ps = self.stream['pandaStates'][0]
      prev = getattr(ps, key)
      setattr(ps, key, value)
      self.assertFalse(self.cleared())
      with self.assertRaises(RuntimeError):
        self.emergency()
      setattr(ps, key, prev)
    self.restart.assert_not_called()

  def test_live_bus_must_settle_after_output_stops(self):
    states = self.stream['pandaStates']
    ps = states[0]
    ps.ignitionCan = True
    gate = guard.RelayReturn()
    def sample(t):
      return gate.observe(states, t * 100_000_000)
    for t in range(14):
      self.assertFalse(sample(t))  # no ECAN traffic
    for t in range(14, 24):
      ps.canState0.totalRxCnt += 20
      if t == 20:
        ps.canState2.totalErrorCnt += 1
      self.assertFalse(sample(t))
    for t in range(24, 31):
      ps.canState0.totalRxCnt += 20
      self.assertEqual(sample(t), t == 30)
    ps.canState0.totalRxCnt += 20
    ps.canState0.totalTxCnt += 1
    self.assertFalse(sample(31))
    self.assertFalse(sample(45))

  def test_relay_faults_or_missing_harness(self):
    for key, value in [('faults', ['outputReadback']), ('faultStatus', 'faultPerm'),
                       ('heartbeatLost', True), ('harnessStatus', 'notConnected'), ('safetyModel', 'hyundaiCanfd')]:
      states = Stream()['pandaStates']
      states[0].ignitionLine = True
      setattr(states[0], key, value)
      gate = guard.RelayReturn()
      for t in range(15):
        states[0].canState0.totalRxCnt += 1
        self.assertFalse(gate.observe(states, t * 100_000_000))

  def test_manager_requires_clean_pandad_exit_and_live_evidence(self):
    for count, status, frozen, expected in [(20, 0, False, True), (4, 0, False, False),
                                             (20, -9, False, False), (20, 0, True, False)]:
      sm = Stream()
      sm['deviceState'].started = False
      sm.updated['pandaStates'] = not frozen
      feedback = NS(sm=sm, cleared=lambda *a: True)
      pandad = Mock()
      pandad.proc.is_alive.side_effect = lambda: sm.now < 10. + count*.1
      pandad.stop.return_value = status
      self.assertEqual(guard.verify_manager_reboot(self.params, pandad, feedback=feedback, clock=lambda: sm.now), expected)

  def test_manager_rejects_uncoordinated_onroad_reboot(self):
    self.params.get.return_value = None
    pandad = Mock()
    feedback = NS(sm=self.stream, cleared=lambda *a: True)
    self.assertFalse(guard.verify_manager_reboot(self.params, pandad, feedback=feedback))
    pandad.stop.assert_not_called()

  def test_live_handoff_requires_continuous_disengagement_and_can(self):
    for failure in (None, 'engage', 'can', 'lease'):
      sm = Stream()
      ps = sm['pandaStates'][0]
      ps.ignitionLine = True
      self.params.get.return_value = '25'
      def tick(timeout):
        Stream.update(sm, timeout)
        ps.canState0.totalRxCnt += 50
        if sm.now > 11.5:
          sm['carControl'].latActive = failure == 'engage'
          sm['carState'].canValid = failure != 'can'
          if failure == 'lease':
            self.params.get.return_value = None
      sm.update = tick
      feedback = NS(sm=sm, cleared=lambda *a: True)
      pandad = Mock()
      pandad.proc.is_alive.side_effect = lambda: sm.now < 12.
      pandad.stop.return_value = 0
      result = guard.verify_manager_reboot(self.params, pandad, feedback=feedback, clock=lambda: sm.now + .001)
      self.assertEqual(result, failure is None, failure)
