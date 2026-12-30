"""Disengage and verify fresh control feedback before agent-triggered reboot."""
import math
import subprocess
import threading
import time

REQUEST_KEY = "KisaRebootRequest"
LEASE_SECONDS = 15.0
REBOOT_LOCK = threading.Lock()


def reboot_requested(params, now=None):
  try:
    raw = params.get(REQUEST_KEY)
  except Exception:
    # An older native Params build has no key; do not crash driving processes.
    return False
  if not raw:
    return False
  try:
    deadline = float(raw)
    now = time.monotonic() if now is None else now
    return math.isfinite(deadline) and now < deadline <= now + LEASE_SECONDS + 2
  except (TypeError, ValueError):
    return False


def panda_off(states):
  return bool(states) and all(str(ps.pandaType) != 'unknown' and not ps.ignitionLine and not ps.ignitionCan and
                              not ps.controlsAllowed and str(ps.safetyModel) == 'noOutput' and not ps.faults
                              for ps in states)


class RelayReturn:
  """KYD: verify Panda readback and post-handoff bus health, not just a mode request."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.last = self.since = self.snapshot = None

  def observe(self, states, stamp, *, ignition_off=False):
    if not states or any(str(p.pandaType) == 'unknown' or str(p.safetyModel) != 'noOutput' or
                         p.controlsAllowed or p.faults or str(p.faultStatus) != 'none' or p.heartbeatLost
                         for p in states):
      self.reset()
      return False
    current = []
    for p in states:
      awake = p.ignitionLine or p.ignitionCan
      if (ignition_off and awake) or (awake and str(p.harnessStatus) not in ('normal', 'flipped')):
        self.reset()
        return False
      buses = (p.canState0, p.canState1, p.canState2)
      if any(b.busOff or b.errorWarning or b.errorPassive for b in buses):
        self.reset()
        return False
      counters = tuple((b.busOffCnt, b.totalErrorCnt, b.totalRxLostCnt, b.totalTxLostCnt, b.canCoreResetCnt,
                        b.totalTxCnt, b.totalFwdCnt) for b in buses)
      current.append((awake, str(p.harnessStatus), p.rxBufferOverflow, p.spiErrorCount, counters,
                      tuple(b.totalRxCnt for b in buses)))

    stable = (self.last is not None and 0 < stamp-self.last <= 300_000_000 and
              len(current) == len(self.snapshot))
    if stable:
      for cur, prev in zip(current, self.snapshot, strict=True):
        # With ignition on, require fresh vehicle traffic on ECAN every sample.
        # With ignition off a sleeping bus may legitimately have zero frames.
        if cur[:-1] != prev[:-1] or (cur[0] and cur[-1][0] <= prev[-1][0]):
          stable = False
    if not stable:
      self.since = stamp
    self.last, self.snapshot = stamp, current
    return stamp-self.since >= 1_000_000_000


def verify_manager_reboot(params, pandad, *, feedback=None, clock=time.monotonic):
  """Keep manager running on failure. Its normal process loop will restart pandad."""
  feedback = DeviceFeedback() if feedback is None else feedback
  start = clock()
  while not feedback.cleared(start, clock(), params):
    if clock()-start >= 2.:
      return False
  # The sender must be inhibited until the handoff has completed.
  onroad = feedback.sm['deviceState'].started
  if onroad and not reboot_requested(params, clock()):
    return False

  monitor = RelayReturn()
  sm = feedback.sm
  if pandad.proc is None or not pandad.proc.is_alive():
    return False
  pandad.stop(block=False)
  start = clock()
  confirmed = False
  while clock()-start < 3.5:
    sm.update(150)
    now = clock()
    # KYD: abort on renewed engagement or loss of decoded vehicle CAN.
    if sm['deviceState'].started != onroad or not params.get_bool('DoReboot'):
      return False
    if onroad and (not reboot_requested(params, now) or not controls_clear(sm, now)):
      return False
    if sm.updated['pandaStates']:
      stamp = sm.logMonoTime['pandaStates']
      if stamp < round(start*1e9):
        continue
      if not sm.valid['pandaStates'] or not 0 <= round(now*1e9)-stamp <= 300_000_000:
        return False
      confirmed = monitor.observe(sm['pandaStates'], stamp, ignition_off=not onroad)
    if pandad.proc is None or not pandad.proc.is_alive():
      break
  if not confirmed or pandad.proc is None or pandad.proc.is_alive() or monitor.last is None:
    return False
  return 0 <= round(clock()*1e9)-monitor.last <= 400_000_000 and pandad.stop() == 0


def controls_clear(sm, now):
  for key in ('selfdriveState', 'carControl', 'carState'):
    if not sm.valid[key] or not 0 <= now - sm.logMonoTime[key] / 1e9 <= .25:
      return False
  sd, cc, cs = sm['selfdriveState'], sm['carControl'], sm['carState']
  return cs.canValid and not (sd.enabled or sd.active or cc.enabled or cc.latActive or cc.longActive or cs.cruiseState.enabled)


class DeviceFeedback:
  def __init__(self):
    import openpilot.cereal.messaging as messaging
    self.sm = messaging.SubMaster(['deviceState', 'selfdriveState', 'carControl', 'carState', 'pandaStates'])

  def cleared(self, since, now, params):
    self.sm.update(100)
    now = time.monotonic()
    def fresh(service):
      stamp = self.sm.logMonoTime[service] / 1e9
      return self.sm.valid[service] and since <= stamp <= now and now - stamp < 1.0
    if not fresh('deviceState'):
      return False
    if not self.sm['deviceState'].started:
      if not (params.get_bool('IsOffroad') and fresh('pandaStates') and
              now - self.sm.logMonoTime['pandaStates'] / 1e9 <= .3 and panda_off(self.sm['pandaStates'])):
        return False
      if fresh('carControl') and (self.sm['carControl'].enabled or self.sm['carControl'].latActive or self.sm['carControl'].longActive):
        return False
      if fresh('selfdriveState') and (self.sm['selfdriveState'].enabled or self.sm['selfdriveState'].active):
        return False
      if fresh('carState') and self.sm['carState'].cruiseState.enabled:
        return False
      return True
    if not all(fresh(s) for s in ('selfdriveState', 'carControl', 'carState')):
      return False
    return controls_clear(self.sm, now)


class RebootGuard:
  def __init__(self, params, log=print, feedback=None, clock=time.monotonic, sleep=time.sleep):
    self.params, self.log = params, log
    self.feedback = DeviceFeedback() if feedback is None else feedback
    self.clock, self.sleep = clock, sleep
    self.stop = threading.Event()
    self.heartbeat = None
    self.locked = False

  def __enter__(self):
    if not REBOOT_LOCK.acquire(blocking=False):
      raise RuntimeError('Another reboot operation is in progress')
    self.locked = True
    try:
      self.started = self.clock()
      self.refresh()
      self.heartbeat = threading.Thread(target=self.keep_alive, daemon=True)
      self.heartbeat.start()
      self.log('Disengage requested; waiting for controls and vehicle cruise to clear...')
      self.wait_clear()
      return self
    except Exception:
      self.__exit__(None, None, None)
      raise

  def refresh(self):
    self.params.put(REQUEST_KEY, str(self.clock() + LEASE_SECONDS), block=True)

  def keep_alive(self):
    while not self.stop.wait(1.0):
      try:
        self.refresh()
      except Exception:
        self.stop.set()

  def wait_clear(self, timeout=10.0):
    deadline, stable = self.clock() + timeout, None
    while self.clock() < deadline:
      if self.stop.is_set() or not reboot_requested(self.params, self.clock()):
        raise RuntimeError('Disengage request expired; reboot cancelled')
      now = self.clock()
      if self.feedback.cleared(self.started, now, self.params):
        stable = now if stable is None else stable
        if now - stable >= 1.0:
          self.log('Disengage confirmed (controls inactive, vehicle cruise off).')
          return
      else:
        stable = None
      self.sleep(0.05)
    raise RuntimeError('Disengage/state confirmation timed out; reboot cancelled')

  def reboot(self):
    # Check again after long Git/model operations; never rely on an old acknowledgement.
    self.started = self.clock()
    self.wait_clear()
    # KYD: always let manager stop card and pandad before the OS restarts.
    self.log('Requesting manager shutdown and reboot.')
    self.params.put_bool('DoReboot', True, block=True)
    # Keep the request alive while manager/OS shuts down. Release if shutdown stalls.
    for _ in range(50):
      self.sleep(.2)
      if not self.params.get_bool('DoReboot'):
        raise RuntimeError('Reboot cancelled: manager did not confirm controls, relay or CAN stability')

  def __exit__(self, *_):
    self.stop.set()
    if self.heartbeat is not None:
      self.heartbeat.join(timeout=2.0)
    try:
      if self.heartbeat is not None:
        self.params.remove(REQUEST_KEY)
    finally:
      if self.locked:
        self.locked = False
        REBOOT_LOCK.release()


def emergency_reboot(log, *, stream=None, clock=time.monotonic, restart=None):
  """KYD: permit an explicit OS restart only with continuous ignition-off Panda feedback."""
  if not REBOOT_LOCK.acquire(blocking=False):
    raise RuntimeError('Another reboot operation is in progress')
  try:
    if stream is None:
      import openpilot.cereal.messaging as messaging
      stream = messaging.SubMaster(['pandaStates'])
    started = clock()
    monitor = RelayReturn()
    first = last = None
    log('Checking ignition and Panda output state before emergency reboot...')
    while clock() - started < 6.:
      stream.update(150)
      now = clock()
      stamp = stream.logMonoTime['pandaStates']
      if not stream.updated['pandaStates'] or stamp < round(started*1e9):
        continue
      states = stream['pandaStates']
      if not (stream.valid['pandaStates'] and 0 <= round(now*1e9)-stamp <= 300_000_000 and panda_off(states)):
        raise RuntimeError('Reboot cancelled: turn ignition off and verify Panda is inactive')
      if last is None or not 0 < stamp-last <= 300_000_000:
        first = stamp
      last = stamp
      if monitor.observe(states, stamp, ignition_off=True) and stamp-first >= 2_000_000_000:
        log('Ignition off and Panda outputs disabled. Requesting OS reboot.')
        if restart is None:
          subprocess.run(['sudo', '-n', 'reboot'], check=True)
        else:
          restart()
        return
    raise RuntimeError('Reboot cancelled: no stable Panda feedback')
  finally:
    REBOOT_LOCK.release()
