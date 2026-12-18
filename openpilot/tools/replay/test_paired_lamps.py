import unittest
import numpy as np

from openpilot.tools.replay.paired_lamps import PairedLampTracker, candidates


class TestPairedLamps(unittest.TestCase):
  red = [(200, 100), (290, 101)]
  green = [(225, 100), (315, 101)]

  def setUp(self):
    self.tracker = PairedLampTracker()
    self.t = 0.

  def tick(self, red, green, stopped=True):
    self.t += .05
    return self.tracker.update(self.t, (red, green), stopped)

  def arm(self):
    for _ in range(20):
      state = self.tick(self.red, [])
    self.assertEqual(state, 'red')

  def test_image(self):
    rgb = np.zeros((760, 1344, 3), dtype=np.uint8)
    for x, y in self.red:
      rgb[112+y:121+y, 336+x:345+x] = (245, 66, 34)
    self.assertEqual(candidates(rgb), ([(204, 104), (294, 105)], []))
    self.assertIsNone(candidates(rgb[:500]))
    rgb[:] = (0, 236, 240)
    self.assertIsNone(candidates(rgb))

  def test_requires_history_and_both_heads(self):
    for _ in range(15):
      self.assertEqual(self.tick([], self.green), 'unknown')
    self.arm()
    for _ in range(4):
      self.assertEqual(self.tick([], self.green), 'unknown')
    self.assertEqual(self.tick([], self.green), 'green')
    self.assertNotEqual(self.tick(self.red, self.green), 'green')

  def test_conflict_wrong_location_and_dropouts(self):
    for red, green, stopped in [(self.red[:1], self.green, True), ([], self.green[:1], True),
                                ([], [(225, 120), (315, 121)], True), ([], self.green, False),
                                ([], [(225, 100), (325, 101)], True), ([], [], True)]:
      self.arm()
      for _ in range(10):
        self.assertNotEqual(self.tick(red, green, stopped), 'green')
    self.arm()
    self.t += .1
    for _ in range(10):
      self.assertEqual(self.tick([], self.green), 'unknown')
