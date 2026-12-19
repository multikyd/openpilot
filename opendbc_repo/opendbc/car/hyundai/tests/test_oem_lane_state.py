import unittest
from unittest.mock import patch

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags


class TestOemLaneState(unittest.TestCase):
  def test_lane_state_without_optional_object_frame(self):
    cp = structs.CarParams()
    cp.carFingerprint = CAR.HYUNDAI_IONIQ_5_PE
    cp.init("safetyConfigs", 1)
    cp.flags = int(HyundaiFlags.CANFD | HyundaiFlags.EV | HyundaiFlags.CANFD_CAMERA_SCC)
    # The camera reports both lane messages but not the optional 0x162 object ranges.
    with patch("opendbc.car.hyundai.carstate.Params") as params:
      params.return_value.get.return_value = repr([{}, {}, {0x161: 32, 0x1ea: 32}])
      cs = CarState(cp)
    parsers = cs.get_can_parsers(cp)
    cam = parsers[Bus.cam]
    packer = CANPacker(DBC[cp.carFingerprint][Bus.pt])

    def sample(t, colors=True, state=True):
      frames = []
      if colors:
        frames.append(packer.make_can_msg("CCNC_0x161", cam.bus, {"LANELINE_LEFT": 6}))
      if state:
        frames.append(packer.make_can_msg("ADRV_0x1ea", cam.bus, {"ADRV_HDA_STATE": 2}))
      cam.update([(t, frames)])
      result = cs.update(parsers)
      return result.oemLaneChangeStateValid, result.leftOemLaneChangeReady, result.rightOemLaneChangeReady

    off, left = (False, False, False), (True, True, False)
    self.assertEqual(sample(1, False, False), off)
    self.assertEqual(sample(50_000_000), left)
    self.assertEqual(sample(250_000_000, False), left)
    self.assertEqual(sample(250_000_001, False), off)
    self.assertEqual(sample(300_000_000), left)
    self.assertEqual(sample(500_000_001, state=False), off)
    self.assertEqual(sample(550_000_000), left)
