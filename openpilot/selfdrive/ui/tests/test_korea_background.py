import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.selfdrive.ui.mici.onroad import korea_background as maps


class TestKoreaBackground(unittest.TestCase):
  def setUp(self):
    self.bg = maps.KoreaBackground()
    self.addCleanup(self.bg.close)

  def test_real_roads(self):
    for lon, lat in ((126.97839, 37.5655), (129.0756, 35.1796), (126.5312, 33.4996)):
      with self.subTest(lon=lon):
        _, image = self.bg._load(lon, lat, 1.5)
        self.assertIsNotNone(image)
        self.assertEqual(image.shape, (maps.CANVAS, maps.CANVAS, 3))
        self.assertGreater(image.max(), 50)

  def test_missing_file_keeps_overlay_available(self):
    nav = SimpleNamespace(previewLongitude=126.97839, previewLatitude=37.5655, xPosAngle=90.)
    rect = SimpleNamespace(width=148, y=0)
    origin = SimpleNamespace(x=74, y=120)
    with patch.object(maps, 'ARCHIVE', Path('missing-kyd-map.pmtiles')), patch.object(maps.cloudlog, 'exception'):
      self.bg.draw(rect, origin, .5, nav)
      with self.assertRaises(FileNotFoundError):
        self.bg.pending.result(timeout=5)
      self.bg.draw(rect, origin, .5, nav)
      self.assertIsNone(self.bg.anchor)
      self.assertIsNone(self.bg.pending)
      self.assertGreater(self.bg.retry_at, maps.time.monotonic())

  def test_outside_korea_skips_loading(self):
    nav = SimpleNamespace(previewLongitude=0., previewLatitude=0., xPosAngle=90.)
    self.bg.draw(None, None, .5, nav)
    self.assertIsNone(self.bg.pending)
