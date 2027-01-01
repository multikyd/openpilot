import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

from opendbc.can import CANPacker
from opendbc.car.hyundai import blinker_test as signals
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import Spas2ObserverParser

DBC = "hyundai_canfd_generated"


class TestSpasSync(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    base = Path(tmp.name)
    app = signals.BlinkerTestSender(base / "request", base / "status", base / "cancel")
    signals.write_json(app.request_path, dict(action="left", id="one", start=100., deadline=103., expires=100.6))
    self.parser = Spas2ObserverParser(DBC, [], 0)
    self.stock = CANPacker(DBC)
    self.ctrl = NS(CP=NS(flags=0, safetyConfigs=[NS(safetyParam=signals.SAFETY_FLAG)]), CAN=NS(ECAN=0),
                   packer=CANPacker(DBC), spas_sender=app, blinker_test=app, signal_params=None,
                   overtake_signal_test=None, tbt_blinker=None, frame=0, last_spas_direction_ns=None,
                   next_auto_signal_frame=None, last_spas2_rx=None, last_spas2_tx_counter=None)
    self.cs = NS(out=NS(canValid=True, gearShifter="drive", standstill=True, doorOpen=False,
                        leftBlinker=False, rightBlinker=False), stock_spas_mode=0)

  def tick(self, ms, counter=None, *, frame=None):
    self.ctrl.frame = ms // 10 if frame is None else frame
    ns = 100_000_000_000 + ms * 1_000_000
    if counter is not None:
      msg = self.stock.make_can_msg("SPAS2", 0, {"COUNTER": counter})
      self.parser.update([(ns, [msg])])
    self.cs.stock_spas2 = self.parser.stock_spas2
    self.cs.stock_spas_time = ns / 1e9
    self.cs.lamp_feedback_ns = ns
    msgs = CarController._create_kyd_blinker_messages(self.ctrl, NS(), self.cs, False, False, ns)
    if msgs:
      (addr, data, bus), = msgs
      self.assertEqual((addr, bus, len(data)), (362, 0, 32))
      cmd = data[16] >> 5
      self.assertEqual(data[3:], bytes(13) + bytes([cmd << 5]) + bytes(15))
      check = Spas2ObserverParser(DBC, [], 0)
      check.update([(ns, msgs)])
      self.assertEqual(check.stock_spas2, (ns, data[2]))
      return data[2], cmd

  def start_navigation(self, action="left"):
    app = self.ctrl.blinker_test
    app.request_path.unlink()
    base = app.request_path.parent
    self.ctrl.tbt_blinker = signals.BlinkerTestSender(base / "nav", base / "nav_status", base / "nav_cancel", tbt=True)
    self.ctrl.signal_params = NS(get_bool=lambda key: key == "NavTurnSignalExperiment")
    signals.write_json(self.ctrl.tbt_blinker.request_path,
                       dict(action=action, id="nav", start=100., deadline=110., expires=100.6, stationary=False))
    self.cs.out = NS(**vars(self.cs.out), blinkerStalkSupported=True, blinkerStalkValid=True,
                     seatbeltUnlatched=False, vEgo=6., gasPressed=False)
    self.cs.out.standstill = False
    self.assertEqual(self.tick(0, 10), (11, 0))

  def test_navigation_late_sample_rebases_cadence(self):
    self.start_navigation("right")
    self.assertEqual(self.tick(20, 11), (12, 4))
    self.assertIsNone(self.tick(40, 11))
    self.assertEqual(self.tick(50, 12), (13, 4))
    self.assertIsNone(self.tick(60, 13))
    self.assertEqual(self.tick(70), (14, 4))
    self.assertEqual(self.ctrl.spas_sender.sent, 3)

  def test_navigation_short_interval_waits(self):
    self.start_navigation()
    self.assertEqual(self.tick(20, 11), (12, 3))
    self.assertIsNone(self.tick(34, 12, frame=4))
    self.assertEqual(self.tick(44, frame=5), (13, 3))
    self.assertIsNone(self.tick(54, 13, frame=6))

  def test_navigation_stalk_preempts_retry(self):
    self.start_navigation()
    self.tick(20, 11)
    self.assertIsNone(self.tick(40))
    self.cs.out.leftBlinkerStalk = True
    for i in range(10):
      self.assertEqual(self.tick(50 + 20 * i, 12 + i), (13 + i, 0))
      self.assertIsNone(self.tick(60 + 20 * i))
    self.assertIsNone(self.ctrl.next_auto_signal_frame)

  def test_turn_resumes_on_fresh_stalk_and_new_stock_counter(self):
    self.start_navigation("right")
    tx = self.ctrl.tbt_blinker
    request = signals.read_json(tx.request_path)
    signals.write_json(tx.request_path, dict(request, turn_entered=True))
    self.assertEqual(self.tick(20, 11), (12, 4))
    self.cs.out.blinkerStalkValid = False
    for ms in (40, 60, 80):
      self.assertIsNone(self.tick(ms, 11 + ms // 20))
    self.cs.out.blinkerStalkValid = True
    self.assertEqual(self.tick(100, 16), (17, 4))
    self.assertEqual(tx.sent, 2)

  def test_navigation_stock_loss(self):
    self.start_navigation()
    self.tick(20, 11)
    for ms in range(40, 80, 10):
      self.assertIsNone(self.tick(ms))
    self.assertEqual(self.tick(80), (13, 0))
    self.assertEqual(self.tick(100, 15), (16, 0))

  def start_overtake(self):
    base = self.ctrl.blinker_test.request_path.parent
    self.ctrl.blinker_test.request_path.unlink()
    passing = signals.BlinkerTestSender(base / "pass", base / "pass_status", base / "pass_cancel",
                                        allow_moving=True, moving_road_test=True)
    self.ctrl.overtake_signal_test = passing
    self.ctrl.signal_params = NS(get_bool=lambda key: key in ("AutomaticOvertakeEnabled", "MovingBlinkerRoadTest"))
    signals.write_json(passing.request_path, dict(action="left", id="pass", start=100., deadline=110., expires=100.6))
    self.cs.out = NS(**vars(self.cs.out), blinkerStalkSupported=True, blinkerStalkValid=True,
                     leftBlinkerStalk=False, rightBlinkerStalk=False, vEgo=25.)
    self.cs.out.standstill = False
    self.cs.left_lamp_raw = False
    self.assertEqual(self.tick(0, 10), (11, 0))
    self.assertEqual(self.tick(20, 11), (12, 3))
    return passing

  def test_overtake_late_sample_with_navigation_disabled(self):
    passing = self.start_overtake()
    self.assertIsNone(self.tick(40, 11))
    self.assertEqual(self.tick(50, 12), (13, 3))
    self.assertIsNone(self.tick(60, 13))
    self.assertEqual(self.tick(70), (14, 3))
    self.assertEqual(passing.sent, 3)

  def test_overtake_min_interval_and_stalk(self):
    self.start_overtake()
    self.assertIsNone(self.tick(34, 12, frame=4))
    self.assertEqual(self.tick(44, frame=5), (13, 3))
    self.assertIsNone(self.tick(70))
    self.cs.out.rightBlinkerStalk = True
    self.assertEqual(self.tick(80, 13), (14, 0))

  def test_overtake_preserves_lamp_pause(self):
    passing = self.start_overtake()
    passing.cadence.retry_at = 100.15
    self.assertIsNone(self.tick(40))
    self.assertEqual(self.ctrl.next_auto_signal_frame, 6)
    for ms in range(50, 160, 10):
      self.assertIsNone(self.tick(ms, ms // 10 + 10))
    self.assertEqual(self.tick(160, 26), (27, 3))

  def test_overtake_flash_limit_preempts_retry(self):
    passing = self.start_overtake()
    passing.flashes = signals.OVERTAKE_FLASH_LIMIT - 1
    self.cs.left_lamp_raw = True
    self.assertIsNone(self.tick(40))
    self.cs.left_lamp_raw = False
    self.assertEqual(self.tick(50, 12), (13, 0))
    self.assertEqual(passing.reason, "flashes_complete")

  def test_nominal_50_hz_and_wrap(self):
    for i in range(50):
      expected = ((255 + i // 2) % 256, 3 if i else 0) if i % 2 == 0 else None
      self.assertEqual(self.tick(i * 10, (254 + i // 2) % 256 if i % 2 == 0 else None), expected)

  def test_wait_for_next_even_frame(self):
    self.assertEqual(self.tick(0, 20), (21, 0))
    self.assertIsNone(self.tick(20))
    self.assertEqual(self.ctrl.spas_sender.sent, 0)
    self.assertIsNone(self.tick(30, 21))
    self.assertEqual(self.tick(40, 22), (23, 3))
    self.assertIsNone(self.tick(60, 22))

  def test_frame_cadence_with_jitter_and_stall(self):
    self.tick(0, 40)
    self.assertEqual(self.tick(20, 41), (42, 3))
    self.assertIsNone(self.tick(30, 42))
    self.assertEqual(self.tick(37, frame=4), (43, 3))
    self.assertIsNone(self.tick(110, 43, frame=5))
    self.assertEqual(self.tick(120, 44, frame=6), (45, 3))
    self.assertIsNone(self.tick(121, 45, frame=7))

  def test_panda_interval_skips_but_does_not_count_a_request(self):
    self.tick(0, 10)
    self.assertEqual(self.tick(20, 11), (12, 3))
    self.assertIsNone(self.tick(34, 12, frame=4))
    self.assertEqual(self.ctrl.spas_sender.sent, 1)
    self.assertIsNone(self.tick(40, frame=5))
    self.assertEqual(self.tick(50, 13, frame=6), (14, 3))
    self.assertEqual(self.tick(65, 14, frame=8), (15, 3))

  def test_early_neutral_is_not_blocked_by_direction_interval(self):
    self.tick(0, 1)
    self.assertEqual(self.tick(20, 2), (3, 3))
    self.cs.out.leftBlinkerStalk = True
    self.assertEqual(self.tick(33, 3, frame=4), (4, 0))

  def test_loss_and_no_lease_revival(self):
    self.tick(0, 30)
    self.assertEqual(self.tick(20, 31), (32, 3))
    self.assertIsNone(self.tick(40))
    self.assertIsNone(self.tick(60))
    for i in range(10):
      self.assertEqual(self.tick(80 + i * 20), (33 + i, 0))
    self.assertIsNone(self.tick(280, 44))

  def test_stalk_release_even_without_new_stock(self):
    self.tick(0, 1)
    self.assertEqual(self.tick(20, 2), (3, 3))
    self.cs.out.leftBlinkerStalk = True
    self.assertEqual(self.tick(40), (4, 0))

  def test_invalid_inputs(self):
    addr, data, _ = self.stock.make_can_msg("SPAS2", 0, {"COUNTER": 12})
    self.parser.update([(100_000_000_000, [(addr, data, 128), (addr, data, 2), (addr, bytes(32), 0)])])
    self.assertIsNone(self.parser.stock_spas2)
    self.assertIsNone(self.tick(0))

  def test_right_signal_and_early_tick(self):
    signals.write_json(self.ctrl.spas_sender.request_path,
                       dict(action="right", id="two", start=100., deadline=103., expires=100.6))
    self.assertEqual(self.tick(0, 0), (1, 0))
    self.assertIsNone(self.tick(17, 1))
    self.assertEqual(self.tick(20), (2, 4))

  def test_future_sample_and_wrong_bus(self):
    self.parser.stock_spas2 = (100_100_000_000, 50)
    self.assertIsNone(self.tick(0))
    self.ctrl.CAN.ECAN = 1
    self.assertIsNone(self.tick(20, 51))

  def test_stock_parking_preempts(self):
    self.tick(0, 10)
    self.cs.stock_spas_mode = 1
    self.assertEqual(self.tick(20, 11), (12, 0))
