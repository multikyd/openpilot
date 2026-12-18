import unittest
import numpy as np

from openpilot.tools.replay.intersection_review import lamp_shapes, lateral_candidates, symbol


class TestIntersectionReview(unittest.TestCase):
  def test_small_and_overexposed_are_not_round(self):
    self.assertEqual(symbol(np.ones((8, 8), bool)), 'unresolved')
    rgb = np.full((760, 1344, 3), 255, dtype=np.uint8)
    self.assertEqual(lamp_shapes(rgb, [(300, 120)]), ['overexposed'])
    self.assertEqual(lamp_shapes(rgb, None), [])

  def test_resolved_shapes(self):
    y, x = np.indices((21, 33))
    circle = (x-16)**2+(y-10)**2 <= 100
    arrow = ((abs(y-10) <= x) & (x <= 12)) | ((x >= 12) & (abs(y-10) <= 2))
    self.assertEqual(symbol(circle), 'round_candidate')
    self.assertEqual(symbol(arrow), 'left_arrow_candidate')
    self.assertEqual(symbol(arrow[:, ::-1]), 'unknown')

  def test_ambiguous_tracks_are_not_matched(self):
    old = ('vehicle', .8, 20, 30, 80, 40)
    moved = ('vehicle', .7, 50, 30, 80, 40)
    self.assertEqual(list(lateral_candidates([old], [moved])), [(50, 30, 30)])
    self.assertFalse(list(lateral_candidates([old, moved], [moved])))
    self.assertFalse(list(lateral_candidates([old], [old])))
    self.assertFalse(list(lateral_candidates([old], [('person', .9, 50, 30, 80, 40)])))
