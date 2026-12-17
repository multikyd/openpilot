"""Local Protomaps roads for the phone guidance panel. No model or routing inputs."""

import math
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import raylib_nb as rl

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.navigation.pmtiles import PMTiles
from openpilot.selfdrive.navigation.renderer import EARTH_CIRCUMFERENCE, MapRenderer

ARCHIVE = Path(__file__).resolve().parents[3] / 'navigation/korea-roads.pmtiles'
CANVAS = 512
COLORS = np.linspace([13, 28, 35], [99, 118, 132], 256).astype(np.uint8)


class LocalTiles:
  def __init__(self, path):
    self.size = path.stat().st_size
    self.file = path.open('rb')

  def read(self, offset, length):
    self.file.seek(offset)
    return self.file.read(length)

  def prefetch(self, ranges):
    pass

  def close(self):
    self.file.close()


class KoreaBackground:
  """KYD: rotate a cached north-up square on the GPU as the phone heading changes."""

  def __init__(self):
    self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='kyd-map')
    self.renderer = None
    self.pending = None
    self.texture = None
    self.anchor = None
    self.retry_at = 0.

  def _close_archive(self):
    if self.renderer is not None:
      self.renderer.roads.cache_clear()
      self.renderer.archive.close()
      self.renderer = None

  def _load(self, lon, lat, resolution):
    try:
      if self.renderer is None:
        self.renderer = MapRenderer(PMTiles(LocalTiles(ARCHIVE)))
      roads, valid = self.renderer.render_roads(lon, lat, 0., canvas=CANVAS, meters_per_pixel=resolution)
      return (lon, lat, resolution), COLORS[roads] if valid else None
    except Exception:
      self._close_archive()
      raise

  def _upload(self):
    if self.pending is None or not self.pending.done():
      return
    task, self.pending = self.pending, None
    try:
      anchor, pixels = task.result()
      if pixels is None:
        self.anchor = None
        self.retry_at = time.monotonic() + 2.
        return
      if self.texture is None:
        image = rl.Image(None, CANVAS, CANVAS, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8)
        self.texture = rl.load_texture_from_image(image)
        rl.set_texture_filter(self.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
      rl.update_texture(self.texture, pixels)
      self.anchor = anchor
    except Exception:
      self.anchor = None
      self.retry_at = time.monotonic() + 30.
      cloudlog.exception('kyd.offline_map_unavailable')

  def draw(self, rect, origin, scale, nav):
    lon, lat, heading = nav.previewLongitude, nav.previewLatitude, nav.xPosAngle
    if not (124 <= lon <= 132.1 and 32.9 <= lat <= 38.7 and math.isfinite(heading)):
      return
    if self.worker is None:
      return
    self._upload()
    # Two levels keep close turns legible and still cover a 450 m approach.
    desired = 1.5 if scale >= .49 else 3.
    reach = math.hypot(rect.width / 2, origin.y - rect.y) / scale
    margin = -1.
    east = south = 0.
    resolution = desired
    if self.anchor is not None:
      x, y, resolution = self.anchor
      meters = EARTH_CIRCUMFERENCE / 360
      east = (lon - x) * meters * math.cos(math.radians(y))
      south = (y - lat) * meters
      margin = CANVAS / 2 * resolution - max(abs(east), abs(south)) - reach
    if self.pending is None and time.monotonic() >= self.retry_at and (margin < 75. or resolution != desired):
      self.pending = self.worker.submit(self._load, lon, lat, desired)
    if margin < 0.:
      return
    side = CANVAS * resolution * scale
    pivot = rl.Vector2(side / 2 + east * scale, side / 2 + south * scale)
    target = rl.Rectangle(origin.x, origin.y, side, side)
    rl.draw_texture_pro(self.texture, rl.Rectangle(0, 0, CANVAS, CANVAS), target, pivot, -heading, rl.WHITE)

  def close(self):
    if self.texture is not None:
      rl.unload_texture(self.texture)
      self.texture = None
    if self.worker is None:
      return
    self.worker.submit(self._close_archive)
    self.worker.shutdown(wait=False)
    self.worker = None
    self.anchor = None
