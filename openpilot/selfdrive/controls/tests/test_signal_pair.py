import unittest

import numpy as np

from openpilot.selfdrive.modeld.signal_pair import SignalPair


class TestSignalPair(unittest.TestCase):
  def setUp(self):
    self.pair = SignalPair()
    self.t = 0

  def tick(self, green=False, wide=True, delay=0, stopped=True, conflict=False):
    self.t += 50_000_000
    frames = np.full((2, 1152, 1408), 128, dtype=np.uint8)
    for i, (x, y, spacing, shift, size) in enumerate(((690, 248, 90, 20, 2), (680, 328, 36, 8, 1))):
      if i and not wide:
        continue
      for offset in (0, spacing):
        for color in ([True, False] if conflict else [green]):
          col = x+offset+(shift if color else 0)
          row = 768+y//2
          frames[i, row-size:row+size, col-size*2+1:col+size*2:2] = 50 if color else 210
    return self.pair.update(frames.reshape(2, -1), 1408, 768, self.t, self.t+delay, stopped)

  def arm(self):
    for _ in range(20):
      self.assertFalse(self.tick())

  def test_both_views_and_history(self):
    for _ in range(8):
      self.assertFalse(self.tick(True))
    self.arm()
    for _ in range(4):
      self.assertFalse(self.tick(True))
    self.assertTrue(self.tick(True))
    self.assertFalse(self.tick(True, stopped=False))

  def test_missing_desynced_and_conflicting(self):
    for veto in (dict(wide=False), dict(delay=11_000_000), dict(conflict=True)):
      self.arm()
      for _ in range(6):
        self.assertFalse(self.tick(True, **veto))
