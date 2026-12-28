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
                   overtake_signal_test=None, tbt_blinker=None, spas_clock=signals.SpasPollClock(),
                   last_spas2_rx=None, last_spas2_tx_counter=None)
    self.cs = NS(out=NS(canValid=True, gearShifter="drive", standstill=True, doorOpen=False,
                        leftBlinker=False, rightBlinker=False), stock_spas_mode=0)

  def tick(self, ms, counter=None):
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

  def test_nominal_50_hz_and_wrap(self):
    for i in range(50):
      expected = ((255 + i // 2) % 256, 3 if i else 0) if i % 2 == 0 else None
      self.assertEqual(self.tick(i * 10, (254 + i // 2) % 256 if i % 2 == 0 else None), expected)

  def test_wait_for_new_sample_without_consuming_slot(self):
    self.assertEqual(self.tick(0, 20), (21, 0))
    self.assertIsNone(self.tick(20))
    self.assertEqual(self.ctrl.spas_sender.sent, 0)
    self.assertEqual(self.tick(30, 21), (22, 3))
    self.assertIsNone(self.tick(40, 22))
    self.assertEqual(self.tick(50, 23), (24, 3))
    self.assertIsNone(self.tick(70, 23))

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
