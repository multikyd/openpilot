import unittest

from openpilot.selfdrive.kisapilot.nav_preview import RoutePreview


class TestRoutePreview(unittest.TestCase):
  def test_north_then_left(self):
    route = RoutePreview([(127, 37), (127, 37.002), (126.999, 37.002)])
    encoded = route.project(127, 37.001, 0)
    self.assertEqual(encoded, route.project(127, 37.001, 0))
    origin, bend, end = [list(map(float, item.split(','))) for item in encoded.split(';')]
    self.assertEqual(origin, [0, 0, 0])
    self.assertAlmostEqual(bend[0], 111, delta=1)
    self.assertLess(end[1], -80)
    self.assertGreater(end[2], bend[2])

  def test_east_and_reacquire(self):
    route = RoutePreview([(127, 37), (127, 37), (127.01, 37)])
    self.assertEqual(route.project(127, 37, 90), '0.0,0.0,0.0;450.0,0.0,450.0')
    for fix in [(0, 0, 0), (127, 37, float('nan')), (128, 37, 90)]:
      self.assertEqual(route.project(*fix), '')
    self.assertTrue(route.project(127.009, 37, 90))
    self.assertEqual(route.project(127.01, 37, 90), '')

  def test_dense_route_is_bounded(self):
    route = RoutePreview([(127, 37 + i/100000) for i in range(800)])
    encoded = route.project(127, 37, 0)
    self.assertEqual(len(encoded.split(';')), 96)
    self.assertTrue(encoded.endswith(',450.0'))
    self.assertLess(len(encoded), 4096)

  def test_missing_route(self):
    for points in ([], [(127, 37)], [(127, 37)] * 3):
      self.assertEqual(RoutePreview(points).project(127, 37, 0), '')
