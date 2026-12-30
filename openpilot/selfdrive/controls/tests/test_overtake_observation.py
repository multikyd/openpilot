"""Offline checks. Run directly with Python, without modeld, Panda or a CAN connection."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

LIB = Path(__file__).resolve().parents[1] / "lib"


def load_methods():
  # Isolate the actual methods from platform-only cereal and hardware dependencies.
  env = dict(math=math, DT_MDL=.05, BLINKER_LEFT=1, LaneChangeState=NS(off=0, preLaneChange=1, laneChangeStarting=2),
             LaneChangeDirection=NS(left=1, right=2), TurnDirection=NS(none=0))
  for filename, names in (("overtake_plan.py", {"overtake_request_distance"}),
                          ("overtake_traffic.py", {"_left_conflict"}),
                          ("desire_helper.py", {"_observe_overtake", "_advance_lane_change"})):
    tree = ast.parse((LIB / filename).read_text(encoding="utf8"))
    methods = [f for f in ast.walk(tree) if isinstance(f, ast.FunctionDef) and f.name in names]
    exec(compile(ast.Module(body=methods, type_ignores=[]), filename, "exec"), env)
  return env


METHODS = load_methods()


class TestOvertakeObservation(unittest.TestCase):
  def setUp(self):
    self.cs = NS(canValid=True, vEgo=28., steeringPressed=False, steeringTorque=0., gasPressed=False, brakePressed=False,
                 leftBlinkerStalk=False, rightBlinkerStalk=False, leftLaneLine=10, leftBlindspot=False,
                 rightBlindspot=False, oemLaneChangeStateValid=True, leftOemLaneChangeReady=True)
    self.cs.gearShifter, self.cs.doorOpen, self.cs.seatbeltUnlatched = 'drive', False, False
    self.cs.blinkerStalkSupported = self.cs.blinkerStalkValid = True
    self.cs.leftBlinker = self.cs.rightBlinker = False
    self.rear = NS(present=True, radar=True, dPath=3.5, dRel=-65., vLead=27., radarTrackId=2)
    self.radar = NS(frontRadarLeadsLeft=[], leadsLeft=[self.rear],
                    leadOne=NS(present=True, radar=True, dRel=40., vLead=22., modelProb=.95, radarTrackId=1))
    self.dh = NS(overtake_auto_enabled=False, overtake_test_enabled=True, overtake_sim_lead=-1, overtake_advised=True, overtake_sim_frames=0, desireLog="ATC", lane_change_state=0, turn_direction=0,
                 desire_disable_count=0, available_left_lane=True, blindspot_detected_counter=0, laneChangeNeedTorque=0,
                 next_lane_change=False, laneChangeDelay=.1, lane_change_direction=0, desire=0)

  def step(self, busy=False, active=True):
    before = vars(self.dh).copy()
    METHODS["_observe_overtake"](self.dh, self.cs, self.radar, active, busy, 1.3)
    for key, value in before.items():
      if key not in ("desireLog", "overtake_sim_frames", "overtake_sim_lead"):
        self.assertEqual(getattr(self.dh, key), value, key)
    return self.dh.desireLog

  def test_wait_start_and_withdraw(self):
    for _ in range(20):
      self.assertEqual(self.step(), "ATC | SIM-L:preLaneChange")
    self.assertEqual(self.step(), "ATC | SIM-L:would_start")
    self.dh.overtake_advised = False
    self.assertEqual(self.step(), "ATC")
    self.dh.overtake_advised = True
    self.assertTrue(self.step().endswith("preLaneChange"))

  def test_switch_and_lead_change(self):
    for _ in range(21):
      self.step()
    self.radar.leadOne.radarTrackId += 1
    self.assertTrue(self.step().endswith("preLaneChange"))
    self.dh.overtake_test_enabled = False
    self.assertEqual(self.step(), "ATC")
    self.assertEqual(self.dh.overtake_sim_frames, 0)
    self.dh.overtake_test_enabled = True
    self.rear.dRel = -25.
    self.assertIn("blocked:", self.step())

  def test_vetoes(self):
    for key, value, reason in (("leftBlindspot", True, "blindspot"), ("leftLaneLine", 20, "yellow_boundary"),
                               ("brakePressed", True, "driver_override"), ("leftOemLaneChangeReady", False, "oem_not_ready"),
                               ("leftLaneLine", 0, "left_lane_unavailable"), ("vEgo", 10., "speed")):
      old = getattr(self.cs, key)
      setattr(self.cs, key, value)
      self.assertTrue(self.step().endswith("blocked:" + reason))
      setattr(self.cs, key, old)
    self.assertTrue(self.step(active=False).endswith("blocked:inactive"))
    self.dh.laneChangeNeedTorque = 1
    self.assertTrue(self.step().endswith("blocked:torque_required"))

  def test_rear_approach_resets_wait(self):
    self.step()
    self.step()
    self.radar.leadsLeft = [NS(present=True, radar=True, dPath=3.5, dRel=-50., vLead=40., radarTrackId=2)]
    self.assertTrue(self.step().endswith("blocked:left_gap_conflict"))
    self.radar.leadsLeft.clear()
    self.assertTrue(self.step().endswith("blocked:rear_unverified"))
    self.radar.leadsLeft.append(self.rear)
    self.assertTrue(self.step().endswith("preLaneChange"))

  def test_advice_cannot_start_pending_left_or_right(self):
    self.assertTrue(self.step(busy=True).endswith("blocked:existing_request"))
    self.dh.lane_change_state = 1
    self.dh.lane_exist_left_count = self.dh.lane_exist_right_count = NS(counter=50)
    self.dh.lane_change_delay = 0.
    for direction in (1, 2):
      for advised in (False, True):
        self.dh.overtake_advised = advised
        METHODS["_advance_lane_change"](self.dh, self.cs, None, direction, 0., True, True, True, False,
                                        False, False, False, False, False)
        self.assertEqual(self.dh.lane_change_state, 1)
        self.assertEqual(self.dh.lane_change_direction, direction)


if __name__ == "__main__":
  unittest.main(verbosity=2)
