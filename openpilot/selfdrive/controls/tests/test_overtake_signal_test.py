import ast
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest

from opendbc.car.hyundai.blinker_test import BlinkerTestSender, read_json, write_json
from openpilot.selfdrive.controls.lib.overtake_signal_test import OvertakeSignalTest


class TestOvertakeSignalTest(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self.tmp.cleanup)
    root = Path(self.tmp.name)
    self.test = OvertakeSignalTest(root/'request', root/'status', root/'cancel')
    self.args = dict(enabled=True, supported=True, eligible=True, candidate=True, lead_id=63, lamps_off=True)

  def update(self, now, **changes):
    return self.test.update(now, **(self.args | changes))

  def test_disabled_and_missing_capability_never_write_request(self):
    for changes in (dict(enabled=False), dict(supported=False), dict(eligible=False), dict(candidate=False)):
      self.assertFalse(self.update(100., **changes))
      self.assertFalse(self.test.request.exists())

  def test_bounded_left_request_and_no_start_sound_without_feedback(self):
    self.assertFalse(self.update(100.))
    value = read_json(self.test.request)
    self.assertEqual(value['action'], 'left')
    self.assertEqual(value['deadline'], 110.)
    self.assertAlmostEqual(value['expires'], 100.3)
    self.assertFalse(self.update(100.1))

  def test_can_feedback_announces_exactly_once(self):
    self.update(100.)
    write_json(self.test.status, dict(id=self.test.identity, time=100.1, reason='ok', lamp_confirmed=True))
    self.assertTrue(self.update(100.1, lamps_off=False, candidate=False))
    self.assertFalse(self.update(100.15, lamps_off=False, candidate=False))

  def test_wrong_or_stale_feedback_cannot_announce(self):
    self.update(100.)
    for stamp, identity in ((100., 'other'), (99., self.test.identity)):
      write_json(self.test.status, dict(id=identity, time=stamp, reason='ok', lamp_confirmed=True))
      self.assertFalse(self.update(100.1))

  def test_confirmation_bound_to_active_left_request(self):
    self.update(100.)
    key = self.test.identity
    feedback = dict(id=key, time=100.05, reason='ok', action='left', lamp_confirmed=True,
                    left_observed=True, right_observed=False)
    self.assertEqual(self.test.confirmed_lead, -1)
    for change in ({'id': 'old'}, {'action': 'right'}, {'right_observed': True},
                   {'left_observed': False}, {'time': 99.99}, {'lamp_confirmed': False}):
      write_json(self.test.status, feedback | change)
      self.update(100.1, lamps_off=False)
      self.assertEqual(self.test.confirmed_lead, -1)
    write_json(self.test.status, feedback)
    self.update(100.15, lamps_off=False)
    self.assertEqual(self.test.confirmed_lead, 63)
    self.update(100.35, lamps_off=False)
    self.assertEqual(self.test.confirmed_lead, -1)
    write_json(self.test.status, feedback | dict(time=100.4))
    self.update(100.4, lead_id=64)
    self.assertEqual(self.test.confirmed_lead, -1)

  def test_pending_overtake_veto_does_not_interrupt_merging(self):
    path = Path(__file__).parents[1]/'lib/desire_helper.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    helper = next(c for c in tree.body if isinstance(c, ast.ClassDef) and c.name == 'DesireHelper')
    update = next(f for f in helper.body if isinstance(f, ast.FunctionDef) and f.name == 'update')
    guard = next(n for n in update.body if isinstance(n, ast.If) and ast.unparse(n.test).startswith('overtake_enabled and'))
    code = compile(ast.Module(body=[guard], type_ignores=[]), str(path), 'exec')
    states = NS(off=0, preLaneChange=1, laneChangeMerging=3)
    for state in (states.off, states.preLaneChange, states.laneChangeMerging):
      for lamp_lead, left, right in ((-1, True, False), (64, True, False), (63, False, False), (63, True, True)):
        env = dict(self=NS(lane_change_state=state, overtake_auto_enabled=True, overtake_advised=True, overtake_sim_lead=63),
                   LaneChangeState=states, overtake_enabled=True, overtake_lamp_lead=lamp_lead,
                   radarState=NS(leadOne=NS(present=True, radar=True, radarTrackId=63)),
                   carstate=NS(canValid=True, leftBlinker=left, rightBlinker=right, blinkerStalkValid=True,
                               leftBlinkerStalk=False, rightBlinkerStalk=False))
        exec(code, env)
        self.assertEqual(env['overtake_enabled'], state == states.laneChangeMerging)

  def run_trace(self, phase, now, *, lead=63, advice=True, owner=63, direction='left', **changes):
    path = Path(__file__).parents[1]/'plannerd.py'
    if not hasattr(self, 'run_guard'):
      fn = next(f for f in ast.parse(path.read_text(encoding='utf8')).body
                if getattr(f, 'name', '') == 'update_overtake_signal_test')
      scope = dict(cloudlog=NS(event=lambda *a, **kw: None))
      exec(compile(ast.Module(body=[fn], type_ignores=[]), str(path), 'exec'), scope)
      self.run_guard = scope[fn.name]

    class SM(dict):
      def all_checks(self, services): return True

    cs = NS(vEgo=27., canValid=True, gearShifter='drive', doorOpen=False, seatbeltUnlatched=False,
            blinkerStalkSupported=True, blinkerStalkValid=True, leftBlinkerStalk=False, rightBlinkerStalk=False,
            steeringPressed=False, gasPressed=False, brakePressed=False, leftLaneLine=10, leftBlindspot=False,
            leftBlinker=now >= 100.2, rightBlinker=False, standstill=False)
    vars(cs).update(changes)
    sm = SM(carState=cs, carControl=NS(latActive=True, longActive=True),
            kisaNavigation=NS(naviHighway=True, xTurnInfo=-1, xDistToTurn=10000.),
            modelV2=NS(meta=NS(laneChangeState=phase, laneChangeDirection=direction, overtakeSignalOwner=owner)),
            radarState=NS(leadOne=NS(radarTrackId=lead)))
    sm.logMonoTime = {k:round(now * 1e9) for k in sm}
    self.run_guard(sm, self.test, True, True, advice)
    return cs

  def enter_wait(self):
    self.run_trace('off', 100.)
    write_json(self.test.status, dict(id=self.test.identity, time=100.15, reason='ok', action='left',
                                      lamp_confirmed=True, left_observed=True, right_observed=False))
    self.run_trace('off', 100.2)
    self.assertEqual(self.test.confirmed_lead, 63)
    self.run_trace('preLaneChange', 100.25, direction='none', lead=64, advice=False)
    self.assertTrue(self.test.holding)

  def test_owner_is_latched_only_for_automatic_left_change(self):
    path = Path(__file__).parents[1]/'lib/desire_helper.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'update'
              and any(a.arg == 'overtake_lamp_lead' for a in n.args.kwonlyargs))
    latch = next(n for n in fn.body if isinstance(n, ast.If) and 'self.overtake_signal_owner =' in ast.unparse(n))
    code = compile(ast.Module(body=[latch], type_ignores=[]), str(path), 'exec')
    helper = NS(lane_change_state=1, turn_direction=0, lane_change_direction=0, overtake_signal_owner=-1)
    env = dict(self=helper, LaneChangeState=NS(off=0, preLaneChange=1), LaneChangeDirection=NS(right=2),
               TurnDirection=NS(none=0), driver_desire_enabled=False, atc_desire_enabled=False,
               previous_lane_change_state=0, overtake_lamp_lead=63, overtake_enabled=False)
    exec(code, env)
    self.assertEqual(helper.overtake_signal_owner, -1)
    env['overtake_enabled'] = True
    exec(code, env)
    self.assertEqual(helper.overtake_signal_owner, 63)
    env.update(previous_lane_change_state=1, overtake_enabled=False, overtake_lamp_lead=-1)
    helper.lane_change_state, helper.lane_change_direction = 2, 1
    exec(code, env)
    self.assertEqual(helper.overtake_signal_owner, 63)
    helper.lane_change_state = 0
    exec(code, env)
    self.assertEqual(helper.overtake_signal_owner, -1)

  def test_change_ends_even_if_advice_returns(self):
    self.enter_wait()
    self.run_trace('off', 100.3, lead=63, advice=True)
    self.assertIsNone(self.test.identity)
    self.assertEqual(read_json(self.test.request)['action'], 'off')

  def test_unowned_or_right_change_cannot_hold(self):
    for overrides in (dict(owner=-1), dict(owner=64), dict(direction='right')):
      with self.subTest(overrides=overrides):
        self.test = OvertakeSignalTest(self.test.request, self.test.status, self.test.cancel)
        self.run_trace('off', 100.)
        self.run_trace('preLaneChange', 100.1, **overrides)
        self.assertIsNone(self.test.identity)

  def test_holding_preserves_guards(self):
    for overrides in (dict(brakePressed=True), dict(leftBlindspot=True), dict(canValid=False),
                      dict(rightBlinker=True), dict(steeringPressed=True), dict(rightBlinkerStalk=True)):
      with self.subTest(overrides=overrides):
        self.test = OvertakeSignalTest(self.test.request, self.test.status, self.test.cancel)
        self.enter_wait()
        self.run_trace('laneChangeStarting', 100.3, lead=-1, advice=False, **overrides)
        self.assertIsNone(self.test.identity)

  def test_holding_preserves_original_deadline(self):
    self.enter_wait()
    for tick in range(3, 100):
      self.run_trace('laneChangeMerging', 100.+tick*.1, lead=-1, advice=False)
      self.assertEqual(read_json(self.test.request)['deadline'], 110.)
      self.assertIsNotNone(self.test.identity)
    self.run_trace('laneChangeMerging', 110., lead=-1, advice=False)
    self.assertIsNone(self.test.identity)

  def test_offline_left_lamp_lifecycle(self):
    # Synthetic phase trace only, no modeld, vehicle connection or production file paths.
    sender = BlinkerTestSender(self.test.request, self.test.status, self.test.cancel, allow_moving=True, moving_road_test=True)
    for tick in range(251):
      now = 100. + tick * .02
      phase = ('off' if tick < 50 else 'preLaneChange' if tick < 100 else 'laneChangeStarting' if tick < 125
               else 'laneChangeMerging' if tick < 200 else 'laneChangeFinishing' if tick < 250 else 'off')
      cs = self.run_trace(phase, now, lead=63 if tick < 50 else 99, advice=tick < 50,
                          direction='none' if tick == 50 else 'left')
      result = sender.update(now, cs, NS(), True, overtake_lamp=10 <= tick % 40 < 30, raw_lamps=(10 <= tick % 40 < 30, False))
      if tick == 1:
        key = self.test.identity
      if 50 <= tick < 250:
        self.assertEqual(self.test.identity, key)
        self.assertEqual(self.test.confirmed_lead, 63)
        self.assertEqual(result, 3, phase)
      if tick == 250:
        self.assertEqual(result, 0)
        self.assertEqual(read_json(self.test.request)['action'], 'off')
        self.assertIsNone(self.test.identity)

  def test_timeout_no_automatic_repeat_for_same_lead(self):
    self.update(100.)
    for i in range(1, 101): self.update(100.+i*.1)
    self.assertIsNone(self.test.identity)
    self.assertEqual(read_json(self.test.request)['action'], 'off')
    for i in range(1, 700): self.update(110.+i*.1)
    self.assertIsNone(self.test.identity)

  def test_driver_guard_and_toggle_off_cancel_request(self):
    self.update(100.)
    self.update(100.1, eligible=False)
    self.assertEqual(read_json(self.test.request)['action'], 'off')
    self.assertIsNone(self.test.identity)
    self.update(100.2, enabled=False)
    self.assertIsNone(self.test.identity)

  def test_observation_gap_cancels_instead_of_extending(self):
    self.update(100.)
    self.update(100.4)
    self.assertEqual(read_json(self.test.request)['action'], 'off')

  def test_explicit_cancel_and_sender_rejection_are_terminal(self):
    self.update(100.)
    write_json(self.test.cancel, dict(id=self.test.identity))
    self.update(100.1)
    self.assertEqual(self.test.reason, 'cancelled')
    self.test.tested_lead = -1; self.test.cooldown = 0
    self.update(100.2)
    write_json(self.test.status, dict(id=self.test.identity, time=100.3, reason='driver_stalk'))
    self.update(100.3)
    self.assertEqual(self.test.reason, 'sender_guard')

  def test_existing_sender_accepts_request_but_expires_on_heartbeat_loss(self):
    self.update(100.)
    sender = BlinkerTestSender(self.test.request, self.test.status, self.test.cancel,
                              allow_moving=True, moving_road_test=True)
    cs = NS(canValid=True, gearShifter='drive', standstill=False, vEgo=27.,
            doorOpen=False, seatbeltUnlatched=False, blinkerStalkSupported=True, blinkerStalkValid=True,
            leftBlinkerStalk=False, rightBlinkerStalk=False, leftBlinker=False, rightBlinker=False)
    cc = NS(enabled=True, latActive=True, longActive=True)
    self.assertEqual(sender.update(100., cs, cc, True), 0)
    self.assertEqual(sender.update(100.02, cs, cc, True), 3)
    self.assertEqual(sender.update(100.4, cs, cc, True), 0)
    self.assertEqual(sender.reason, 'expired')

  def test_ten_completed_raw_flashes_stop_even_with_held_indicator(self):
    sender = BlinkerTestSender(self.test.request, self.test.status, self.test.cancel, allow_moving=True)
    cs = NS(vEgo=9., canValid=True, gearShifter='drive', standstill=False, doorOpen=False, blinkerStalkSupported=True,
            blinkerStalkValid=True, leftBlinkerStalk=False, rightBlinkerStalk=False, leftBlinker=False, rightBlinker=False)
    for tick in range(401):
      now = 100. + tick * .02
      lamp = tick % 40 >= 20
      cs.leftBlinker = tick >= 20
      self.run_trace('off' if tick < 40 else 'preLaneChange' if tick < 50 else 'laneChangeMerging',
                     now, lead=63 if tick < 40 else -1, advice=tick < 40)
      command = sender.update(now, cs, NS(), True, overtake_lamp=lamp, raw_lamps=(lamp, False))
      self.assertEqual(command, 0 if tick in (0, 400) else 3)
    self.assertEqual(sender.flashes, 10)
    self.assertEqual(sender.reason, 'flashes_complete')
    self.assertEqual(sender.update(108.02, cs, NS(), True, overtake_lamp=False), 0)
    self.run_trace('laneChangeMerging', 108.05, lead=-1, advice=False)
    self.assertEqual(self.test.reason, 'completed')
    self.assertEqual(read_json(self.test.request)['action'], 'off')

  def test_synthetic_lamp_does_not_become_driver_lane_change_request(self):
    path = Path(__file__).parents[1]/'lib/desire_helper.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == '_update_driver_blinker')
    env = dict(BLINKER_LEFT=1, BLINKER_RIGHT=2)
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), env)
    helper = NS(driver_blinker_state=0, laneChangeNeedTorque=0)
    cs = NS(canValid=True, blinkerStalkSupported=True, blinkerStalkValid=True,
            leftBlinkerStalk=False, rightBlinkerStalk=False, leftBlinker=True, rightBlinker=False)
    self.assertEqual(env['_update_driver_blinker'](helper, cs), (0, False, False))


class TestOvertakeCountdown(unittest.TestCase):
  def setUp(self):
    from openpilot.selfdrive.controls.lib.overtake_plan import OvertakeInput, OvertakePlan, observe_original_vehicle
    from openpilot.selfdrive.controls.lib.overtake_traffic import assess_traffic, OvertakeAdviceConfirmation

    path = Path(__file__).parents[1]/'plannerd.py'
    methods = [n for n in ast.parse(path.read_text(encoding='utf8')).body
               if isinstance(n, ast.FunctionDef) and n.name in ('observe_overtake_plan', 'update_overtake_signal_test')]
    env = dict(OvertakeInput=OvertakeInput, observe_original_vehicle=observe_original_vehicle,
               assess_traffic=assess_traffic, OvertakeAdviceConfirmation=OvertakeAdviceConfirmation,
               math=math, cloudlog=NS(event=lambda *a, **kw: None))
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(path), 'exec'), env)
    self.observe, self.signal = env['observe_overtake_plan'], env['update_overtake_signal_test']
    self.plan = OvertakePlan()
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.test = OvertakeSignalTest(*(Path(tmp.name)/name for name in ('request', 'status', 'cancel')))

    class SM(dict):
      def all_checks(self, services): return True

    class Off(str):
      raw = 0

    self.cs = NS(vEgo=27., vCruise=108., canValid=True, gearShifter='drive', doorOpen=False, seatbeltUnlatched=False,
                 blinkerStalkSupported=True, blinkerStalkValid=True, leftBlinkerStalk=False, rightBlinkerStalk=False,
                 steeringPressed=False, gasPressed=False, brakePressed=False, leftLaneLine=10, rightLaneLine=10,
                 leftBlindspot=False, rightBlindspot=False, leftBlinker=False, rightBlinker=False,
                 oemLaneChangeStateValid=True, leftOemLaneChangeReady=True, rightOemLaneChangeReady=True)
    self.lead = NS(radarTrackId=40, vLead=24., dRel=55., present=True, radar=True, modelProb=.99)
    self.sm = SM(carState=self.cs, carControl=NS(latActive=True, longActive=True),
                 kisaNavigation=NS(naviHighway=True, xTurnInfo=-1, xDistToTurn=-1, roadLimitSpeedRaw=110, roadLimitSpeedValid=True),
                 modelV2=NS(meta=NS(laneWidthLeft=3.5, laneWidthRight=3.5, laneChangeCrossed=False,
                                    laneChangeState=Off('off'), laneChangeDirection=NS(raw=0)), laneLineProbs=[.95]*4),
                 radarState=NS(leadOne=self.lead, leadsRight=[], frontRadarLeadsLeft=[], frontRadarLeadsRight=[],
                               leadsCenter=[NS(present=True, radar=True, radarTrackId=50, dRel=165., vLead=30., dPath=0.)],
                               leadsLeft=[NS(present=True, radar=True, radarTrackId=60, dRel=-65., vLead=27., dPath=3.5)]))

  def tick(self, frame, enabled=True, follow_time=1.3):
    self.sm.logMonoTime = {key: 10_000_000_000 + frame*50_000_000 for key in self.sm}
    self.observe(self.sm, self.plan, 0., automatic_enabled=enabled, follow_time=follow_time)
    self.signal(self.sm, self.test, enabled, True, self.plan.pass_advised)
    return self.plan.advice_confirmation.countdown

  def approach(self, speed, request, follow_time=1.3):
    self.cs.vCruise = speed
    self.cs.vEgo = speed/3.6
    self.lead.vLead = 80./3.6
    # Both adjacent flows are faster, so the test needs no fictitious distant center track.
    radar = self.sm['radarState']
    radar.leadsCenter = []
    radar.leadsRight = [NS(present=True, radar=True, radarTrackId=61, dRel=75., vLead=29., dPath=-3.5)]
    for i in range(61):
      self.lead.dRel = request + (self.cs.vEgo-self.lead.vLead)*((60-i)/20.)
      count = self.tick(i, follow_time=follow_time)
      if i < 60:
        self.assertEqual(count, 3 - i//20)
        self.assertFalse(self.plan.pass_advised)
        self.assertFalse(self.test.request.exists())
    self.assertEqual(self.plan.phase, 'signal_left')
    self.assertTrue(self.plan.pass_advised)
    self.assertEqual(read_json(self.test.request)['action'], 'left')

  def test_unverified_rear_never_requests_left_lamp(self):
    radar = self.sm['radarState']
    original = radar.leadsLeft[0]
    for frame in range(180):
      radar.leadsLeft = [] if frame < 80 else [original, NS(**{**vars(original), 'dRel': -25., 'radarTrackId': 71})]
      self.assertEqual(self.tick(frame), 0)
      self.assertFalse(self.plan.pass_advised)
      self.assertFalse(self.test.request.exists())

  def test_100_approaching_80(self):
    self.approach(100., 127.49)

  def test_110_approaching_80(self):
    self.approach(110., 175.)

  def test_short_gap_approaching_80(self):
    self.approach(100., 116.38, .9)

  def test_follow_time_shifts_both_limits(self):
    from openpilot.selfdrive.controls.lib.overtake_plan import OvertakeInput
    for speed in (100., 110.):
      limits = [OvertakeInput(now=0., speed=speed/3.6, lead_speed=80./3.6, follow_time=tf)
                for tf in (.9, 1.1, 1.3, 1.6)]
      for horizon in (0., 3.):
        distances = [x.distance_limit(horizon) for x in limits]
        self.assertEqual(distances, sorted(distances))
        self.assertLess(distances[0], distances[-1])
        self.assertLessEqual(distances[-1], 200. if horizon else 180.)
    for tf in (0., float('nan'), float('inf')):
      self.assertEqual(OvertakeInput(now=0., speed=30., lead_speed=22., follow_time=tf).distance_limit(3.), 0.)

  def test_unstable_distant_lead_needs_full_confirmation(self):
    self.cs.vEgo, self.cs.vCruise = 110./3.6, 110.
    self.lead.vLead, self.lead.dRel = 86./3.6, 138.
    self.sm['radarState'].leadsCenter[0].dRel = 215.
    for i in range(120):
      self.lead.modelProb = .89 if i == 59 else .95
      self.lead.dRel = 138. - i/3.
      self.tick(i)
      self.assertFalse(self.test.request.exists())
    self.tick(120)
    self.assertTrue(self.test.request.exists())

  def test_no_request_outside_adaptive_distance(self):
    self.lead.dRel = 90.
    self.sm['radarState'].leadsCenter[0].dRel = 210.
    for i in range(80):
      self.tick(i)
      self.assertFalse(self.plan.pass_advised)
      self.assertFalse(self.test.request.exists())

  def test_desire_helper_uses_the_same_gap(self):
    from openpilot.selfdrive.controls.lib.overtake_plan import overtake_request_distance
    from openpilot.selfdrive.controls.lib.overtake_traffic import _left_conflict
    path = Path(__file__).parents[1]/'lib/desire_helper.py'
    method = next(n for n in ast.walk(ast.parse(path.read_text(encoding='utf8')))
                  if isinstance(n, ast.FunctionDef) and n.name == '_observe_overtake')
    env = dict(overtake_request_distance=overtake_request_distance, _left_conflict=_left_conflict,
               LaneChangeState=NS(off=0), TurnDirection=NS(none=0))
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), env)
    dh = NS(overtake_auto_enabled=True, overtake_test_enabled=False, overtake_advised=True, desireLog='',
            overtake_sim_lead=-1, lane_change_state=0, turn_direction=0, desire_disable_count=0,
            available_left_lane=True, blindspot_detected_counter=0)
    self.cs.vEgo = 100./3.6
    self.lead.vLead, self.lead.dRel = 80./3.6, 122.
    for follow, expected in ((.9, False), (1.3, True), (0., False)):
      env['_observe_overtake'](dh, self.cs, self.sm['radarState'], True, False, follow)
      self.assertEqual(dh.overtake_ready, expected)

  def change_frame(self, i, state, crossed=False, owner=40, enabled=True):
    meta = self.sm['modelV2'].meta
    meta.laneChangeState = NS(raw=state)
    meta.laneChangeDirection = NS(raw=1 if state else 0)
    meta.laneChangeCrossed = crossed
    meta.overtakeSignalOwner = owner if state else -1
    self.tick(i, enabled)
    return self.plan.decision().recovery_allowed

  def automated_start(self, owner=40):
    for i in range(61):
      self.tick(i)
    self.cs.leftBlinker = True
    for i in range(61, 95):
      self.assertFalse(self.change_frame(i, 1, owner=owner))
    self.assertEqual(self.plan.phase, 'enter_left')
    self.assertFalse(self.change_frame(95, 2, owner=owner))

  def test_crossed_merge_and_same_deadline_after_finishing(self):
    self.automated_start()
    self.assertFalse(self.change_frame(96, 4))
    self.assertTrue(self.change_frame(97, 4, True))
    self.assertTrue(self.change_frame(98, 3, True))
    self.cs.leftBlinker = False
    for i in range(99, 177):
      self.assertTrue(self.change_frame(i, 0))
    self.assertEqual(self.plan.phase, 'passing')
    self.assertFalse(self.change_frame(177, 0))

  def test_skipped_merge_and_switch_off(self):
    self.automated_start()
    self.assertTrue(self.change_frame(96, 3, True))
    self.assertFalse(self.change_frame(97, 3, True, enabled=False))
    self.assertFalse(self.change_frame(98, 3, True))

  def test_manual_change_has_no_recovery(self):
    self.automated_start(owner=-1)
    self.assertFalse(self.change_frame(96, 4, True, owner=-1))
    self.assertFalse(self.change_frame(97, 3, True, owner=-1))
    self.assertFalse(self.change_frame(98, 0))

  def test_countdown_and_request_share_boundary(self):
    for i in range(60):
      self.assertEqual(self.tick(i), 3 - i//20)
      self.assertEqual(self.plan.phase, 'idle')
      self.assertFalse(self.plan.pass_advised)
      self.assertFalse(self.test.request.exists())
    self.assertEqual(self.tick(60), 0)
    self.assertEqual(self.plan.phase, 'signal_left')
    request = read_json(self.test.request)
    self.assertEqual(request['action'], 'left')
    self.assertEqual(request['deadline'], 23.)
    self.cs.leftBlinker = True
    for i in range(61, 96):
      self.assertTrue(self.plan.decision().pass_advised)
      self.assertEqual(self.tick(i), 0)
      current = read_json(self.test.request)
      self.assertEqual((current['id'], current['deadline']), (request['id'], request['deadline']))
    self.assertEqual(self.plan.phase, 'enter_left')

  def test_late_permission_and_new_lead_restart_confirmation(self):
    for i in range(90):
      self.cs.leftOemLaneChangeReady = i >= 5
      if i == 30:
        self.lead.radarTrackId += 1
      self.tick(i)
      self.assertFalse(self.plan.pass_advised)
      self.assertFalse(self.test.request.exists())
    self.tick(90)
    self.assertTrue(self.plan.pass_advised)
    self.assertEqual(self.test.lead_id, 41)
    self.lead.radarTrackId += 1
    self.tick(91)
    self.assertFalse(self.plan.pass_advised)
    self.assertIsNone(self.test.identity)

  def test_blindspot_at_deadline(self):
    for i in range(61):
      self.cs.leftBlindspot = i == 60
      self.tick(i)
    self.assertFalse(self.plan.pass_advised)
    self.assertFalse(self.test.request.exists())
    self.cs.leftBlindspot = False
    self.assertEqual(self.tick(61), 3)

  def test_disabled_signal_stays_off_after_confirmation(self):
    for i in range(65):
      self.tick(i, enabled=False)
    self.assertTrue(self.plan.pass_advised)
    self.assertFalse(self.test.request.exists())


class TestProductionSignalGuard(unittest.TestCase):
  def test_driver_and_stale_guards_and_io_failure(self):
    path = Path(__file__).parents[1]/'plannerd.py'
    method = next(n for n in ast.parse(path.read_text(encoding='utf8')).body
                  if isinstance(n, ast.FunctionDef) and n.name == 'update_overtake_signal_test')
    env = dict(cloudlog=NS(event=lambda *a, **kw: None))
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), env)
    class SM(dict):
      def all_checks(self, services): return True
    cs = NS(vEgo=27., canValid=True, gearShifter='drive', doorOpen=False, seatbeltUnlatched=False,
            blinkerStalkSupported=True, blinkerStalkValid=True, leftBlinkerStalk=False, rightBlinkerStalk=False,
            steeringPressed=False, gasPressed=False, brakePressed=False, leftLaneLine=10, leftBlindspot=False,
            leftBlinker=False, rightBlinker=False)
    sm = SM(carState=cs, carControl=NS(latActive=True, longActive=True),
            kisaNavigation=NS(naviHighway=True, xTurnInfo=-1, xDistToTurn=10000.),
            modelV2=NS(meta=NS(laneChangeState='off')), radarState=NS(leadOne=NS(radarTrackId=63)))
    sm.logMonoTime = {k:100_000_000_000 for k in sm}
    class Probe:
      reason='waiting'; identity=None; announced=False
      def update(self, now, **kwargs): self.arguments=kwargs; return False
    probe = Probe(); run=env['update_overtake_signal_test']
    run(sm, probe, True, True, True)
    self.assertTrue(probe.arguments['eligible'])
    run(sm, probe, True, True, False)
    self.assertFalse(probe.arguments['eligible'])
    for field in ('steeringPressed', 'gasPressed', 'brakePressed', 'leftBlinkerStalk', 'leftBlindspot'):
      setattr(cs, field, True); run(sm, probe, True, True, True)
      self.assertFalse(probe.arguments['eligible']); setattr(cs, field, False)
    sm.logMonoTime['carState'] -= 400_000_000
    run(sm, probe, True, True, True); self.assertFalse(probe.arguments['eligible'])
    def fail(*a, **kw): raise OSError('unavailable')
    probe.update=fail
    self.assertFalse(run(sm, probe, True, True, True))
    self.assertEqual(probe.reason, 'io_error')
