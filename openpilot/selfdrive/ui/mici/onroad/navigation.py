import itertools
from functools import lru_cache
from importlib.resources import as_file
import numpy as np
import raylib_nb as rl

from msgq.visionipc import VisionIpcClient
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.constants import CV
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.navigation.renderer import EGO, ROUTE_INTENSITY, SIZE
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.hud_layout import SPEED_HEADER_HEIGHT
from openpilot.selfdrive.ui.mici.onroad.korea_background import KoreaBackground
from openpilot.selfdrive.ui.onroad.cameraview import CONNECTION_RETRY_INTERVAL
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_DIR, FontWeight, TextAlignment, TextAlignmentVertical
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import UnifiedLabel, gui_label

PANEL_WIDTH = 261
STALE_SECONDS = 3
MARKER_MARGIN = 18  # pixels kept below the ego so its marker stays visible

# Recolor the model's grayscale frame for people: dim the white roads and make the grey route pop. Only the route's
# exact level (and its neighbors) is recolored, so antialiased road edges passing through that grey stay grey.
MAP_COLORS = np.repeat(np.round(np.arange(256) * 0.45).astype(np.uint8)[:, None], 3, axis=1)
MAP_COLORS[ROUTE_INTENSITY - 1:ROUTE_INTENSITY + 2] = (72, 235, 132)


def format_distance(meters: float, *, maneuver: bool = False) -> str:
  """m / ft under 1000 m / 300 m, km / mi beyond."""
  if ui_state.is_metric:
    if maneuver and meters < 1000:
      return f'{round(meters)} m'
    return f'{round(meters / 10) * 10} m' if meters < 1000 else f'{meters / 1000:.1f} km'
  return f'{round(meters * CV.METER_TO_FOOT / 50) * 50} ft' if meters < 300 else f'{meters * CV.METER_TO_MILE:.1f} mi'


# KYD: consume the selected app's live guidance without creating a comma destination.
def external_guidance(sm, started_frame, now):
  key = 'kisaNavigation'
  if not (sm.valid[key] and sm.alive[key] and sm.recv_frame[key] >= started_frame and 0 <= now - sm.recv_time[key] < 1.):
    return None
  nav = sm[key]
  if not nav.naviConnected or nav.naviSource not in ('naver-map', 'tmap'):
    return None
  has_turn = nav.xTurnInfo in (1, 2, 3, 4, 5, 7, 8) and nav.xDistToTurn >= 0
  return nav if has_turn or preview_points(nav.naviPaths) else None


@lru_cache(maxsize=2)
def preview_points(encoded):
  if not encoded or len(encoded) > 4096:
    return ()
  try:
    points = tuple(tuple(map(float, item.split(','))) for item in encoded.split(';'))
  except ValueError:
    return ()
  if not 2 <= len(points) <= 96 or any(len(p) != 3 or not all(abs(v) <= 500 for v in p) for p in points):
    return ()
  return points


def draw_maneuver(center, code, color):
  # KYD: distinguish ramps, turns, roundabouts, U-turns and arrival.
  if code == 8:
    rl.draw_circle_v(center, 13, color)
    rl.draw_circle_v(center, 6, rl.BLACK)
    return
  if code == 5:
    rl.draw_ring(center, 10, 15, -70, 240, 32, color)
    shape = [(-7, -11), (1, -16), (-1, -7)]
  elif code == 7:
    shape = [(11, 15), (11, -7), (5, -14), (-5, -14), (-11, -7), (-11, 7), (-18, 0), (-11, 7), (-4, 0)]
  elif code in (1, 2):
    shape = [(-10, 15), (-10, -7), (13, -7), (5, -15), (13, -7), (5, 1)]
  elif code in (3, 4):
    shape = [(-9, 15), (-9, 6), (11, -14), (0, -14), (11, -14), (11, -3)]
  else:
    return
  sign = -1 if code in (1, 3) else 1
  points = [rl.Vector2(center.x + sign*x, center.y + y) for x, y in shape]
  for a, b in itertools.pairwise(points):
    rl.draw_line_ex(a, b, 5, color)
    rl.draw_circle_v(b, 2.5, color)


def draw_preview(rect, points, turn_distance, color, background, nav):
  # KYD: points are metres forward/right of the vehicle, with cumulative route distance.
  rl.draw_rectangle_rec(rect, rl.Color(13, 28, 35, 255))
  horizon = min(450., max(95., turn_distance + 70.)) if turn_distance > 0 else 280.
  scale = (rect.height - 32) / horizon
  origin = rl.Vector2(rect.x + rect.width / 2, rect.y + rect.height - 19)
  path = [rl.Vector2(origin.x + right*scale, origin.y - forward*scale) for forward, right, _ in points]
  rl.begin_scissor_mode(int(rect.x), int(rect.y), int(rect.width), int(rect.height))
  try:
    background.draw(rect, origin, scale, nav)
    for width, ink in ((11, rl.Color(36, 81, 80, 255)), (5, color)):
      for a, b in itertools.pairwise(path):
        rl.draw_line_ex(a, b, width, ink)
        rl.draw_circle_v(b, width/2, ink)
    for i, (a, b) in enumerate(itertools.pairwise(points)):
      if a[2] < turn_distance <= b[2]:
        t = (turn_distance-a[2]) / (b[2]-a[2])
        marker = rl.Vector2(path[i].x*(1-t)+path[i+1].x*t, path[i].y*(1-t)+path[i+1].y*t)
        rl.draw_circle_v(marker, 6, rl.WHITE)
        rl.draw_circle_v(marker, 3, rl.BLACK)
        break
    rl.draw_circle_v(origin, 10, rl.BLACK)
    rl.draw_circle_v(origin, 8, rl.WHITE)
    rl.draw_circle_v(origin, 5, rl.Color(52, 145, 255, 255))
    if background.anchor is not None:
      credit = rl.Rectangle(rect.x, rect.y+rect.height-11, rect.width, 11)
      rl.draw_rectangle_rec(credit, rl.Color(7, 13, 18, 205))
      gui_label(credit, '(c) OpenStreetMap contributors', 8, rl.WHITE, alignment=TextAlignment.CENTER)
  finally:
    rl.end_scissor_mode()


class NavigationPanel(Widget):
  """Turn instructions around the map frames mapsd publishes for the model."""

  def __init__(self):
    super().__init__()
    self._client = VisionIpcClient('mapsd', VisionStreamType.VISION_STREAM_MAP, True)
    self._last_connect = 0.0
    self._frame_time = 0.0
    self._texture = None
    self._eta_label = UnifiedLabel('', 34, FontWeight.BOLD, rl.WHITE, scroll=True)
    self._accent = rl.Color(155, 230, 185, 255)
    self._muted = rl.Color(162, 175, 185, 255)
    self._road_font = None
    self._road_chars = set()
    self._background = KoreaBackground()

  def _draw_road_name(self, rect, name):
    # KYD: the translation font lacks many syllables used in Korean place names.
    name = " ".join(name.split())[:32]
    if not name:
      return
    if not set(name) <= self._road_chars:
      if self._road_font is not None:
        rl.unload_font(self._road_font)
      if len(self._road_chars) > 384:
        self._road_chars.clear()
      self._road_chars.update(name + ".?")
      codes = sorted(map(ord, self._road_chars))
      with as_file(FONT_DIR) as folder:
        self._road_font = rl.load_font_ex((folder / 'unifont.otf').as_posix(), 16, codes, len(codes))
    font = self._road_font
    size = 16
    title = name
    while name and rl.measure_text_ex(font, title, size, 0).x > rect.width-8:
      name = name[:-1]
      title = name + '...'
    width = rl.measure_text_ex(font, title, size, 0).x
    pos = rl.Vector2(round(rect.x+(rect.width-width)/2), rect.y+rect.height-48)
    # Keep the chosen glyph atlas even when the system locale has its own fallback.
    getattr(rl, '_orig_draw_text_ex', rl.draw_text_ex)(font, title, pos, size, 0, rl.WHITE)

  def render_compact(self, rect, nav):
    # KYD: no route geometry yet. Keep the full camera width and use the space below speed.
    x, y = rect.x + rect.width - SIDE_PANEL_WIDTH, rect.y + SPEED_HEADER_HEIGHT
    if nav.xTurnInfo in (1, 2, 3, 4, 5, 7, 8) and nav.xDistToTurn >= 0:
      draw_maneuver(rl.Vector2(x + SIDE_PANEL_WIDTH/2, y+19), nav.xTurnInfo, self._accent)
      gui_label(rl.Rectangle(x, y+38, SIDE_PANEL_WIDTH, 23), format_distance(nav.xDistToTurn, maneuver=True), 18, rl.WHITE,
                FontWeight.BOLD, alignment=TextAlignment.CENTER)

    elif preview_points(nav.naviPaths):
      # A route can exist between maneuvers. Keep a visible restore target.
      gui_label(rl.Rectangle(x, y, SIDE_PANEL_WIDTH, 62), 'MAP', 20, self._accent,
                FontWeight.BOLD, alignment=TextAlignment.CENTER)

  def render_external(self, rect, nav):
    # KYD: phone guidance uses the existing panel slot without opening a mapsd stream.
    x, y, w = rect.x, rect.y, rect.width
    rl.draw_rectangle_rec(rect, rl.Color(7, 13, 18, 255))
    ink = rl.Color(72, 235, 132, 255)
    code = nav.xTurnInfo if nav.xDistToTurn >= 0 else -1
    turn = code in (1, 2, 3, 4, 5, 7, 8)
    points = preview_points(nav.naviPaths)
    provider = 'NAVER' if nav.naviSource == 'naver-map' else 'TMAP'
    accent = rl.Color(86, 224, 144, 255) if provider == 'NAVER' else rl.Color(100, 180, 255, 255)

    def label(text, top, height, size, color=rl.WHITE):
      gui_label(rl.Rectangle(x+4, y+top, w-8, height), text, size, color, FontWeight.BOLD, alignment=TextAlignment.CENTER)

    if turn:
      draw_maneuver(rl.Vector2(x+23, y+23), code, ink)
      gui_label(rl.Rectangle(x+45, y, w-46, 46), format_distance(nav.xDistToTurn, maneuver=True), 27, rl.WHITE, FontWeight.BOLD)
    else:
      label(provider, 0, 46, 23, accent)
    if points:
      draw_preview(rl.Rectangle(x+4, y+47, w-8, rect.height-101), points, nav.xDistToTurn if turn else 0, ink, self._background, nav)

    text = nav.szTBTMainText if turn else ''
    name = text or nav.szPosRoadName
    if name and name.isascii() and len(name) <= 10:
      label(name, rect.height-53, 26, 20)
    elif name:
      self._draw_road_name(rect, name)
    remaining = []
    if nav.nGoPosTime > 0:
      remaining.append(f'{max(1, round(nav.nGoPosTime/60))} min')
    if nav.nGoPosDist > 0 and (points or turn):
      remaining.append(format_distance(nav.nGoPosDist))
    if remaining:
      label(' / '.join(remaining), rect.height-27, 25, 16, self._muted)

  def _update_state(self):
    if not self._client.is_connected():
      if rl.get_time() - self._last_connect < CONNECTION_RETRY_INTERVAL:
        return
      self._last_connect = rl.get_time()
      if not self._client.connect(False) or not self._client.num_buffers:
        return
      self._unload_texture()
      self._texture = rl.load_texture_from_image(rl.Image(None, SIZE, SIZE, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8))
    frame = self._client.recv(timeout_ms=0)
    if frame is not None and self._texture is not None:
      gray = np.frombuffer(frame.data, dtype=np.uint8, count=SIZE * SIZE)
      rl.update_texture(self._texture, MAP_COLORS[gray])
      # Without a usable map, mapsd publishes black frames with a zero timestamp.
      self._frame_time = rl.get_time() if self._client.timestamp_sof else 0.0

  @property
  def routing(self):
    return ui_state.sm.valid['navInstruction'] and ui_state.sm.alive['navInstruction']

  @property
  def map_ready(self):
    return self._texture is not None and 0 <= rl.get_time() - self._frame_time < STALE_SECONDS

  def _draw_status(self, rect):
    """What the map is waiting on, in place of the map."""
    statuses = (
      ('GPS fix', latest_gps_source(ui_state.sm) is not None),
      ('Route', self.routing),
      ('Map frames', self.map_ready),
    )
    for i, (name, ok) in enumerate(statuses):
      gui_label(rl.Rectangle(rect.x + 10, rect.y + 12 + i * 28, rect.width - 20, 26), f'{name}: {"yes" if ok else "no"}', 22,
                self._accent if ok else self._muted, FontWeight.MEDIUM, alignment_vertical=TextAlignmentVertical.TOP)

  def _render(self, rect):
    x, y = rect.x, rect.y
    rl.draw_rectangle_rec(rect, rl.Color(7, 13, 18, 255))
    instruction = ui_state.sm['navInstruction']
    if self.routing:
      direction = instruction.maneuverModifier
      flip = -1 if 'left' in direction else 1
      # The maneuver arrow on a 1.4x grid, centered in the header's icon box, with round joins for the thick stroke.
      if direction in ('straight', ''):
        shape = [(0, 14), (0, -12), (-6, -5), (0, -12), (6, -5)]
      else:
        shape = [(-flip*9, 14), (-flip*9, -4), (-flip*2, -9), (flip*9, -9), (flip*3, -15), (flip*9, -9), (flip*3, -3)]
      points = [rl.Vector2(x + 31 + 1.4*px, y + 30 + 1.4*py) for px, py in shape]
      for a, b in itertools.pairwise(points):
        rl.draw_line_ex(a, b, 7, self._accent)
      for point in points:
        rl.draw_circle_v(point, 3.5, self._accent)
      gui_label(rl.Rectangle(x+64, y+11, rect.width-72, 40), format_distance(max(0, instruction.maneuverDistance)), 34, rl.WHITE, FontWeight.BOLD,
                alignment_vertical=TextAlignmentVertical.TOP)
    else:
      gui_label(rl.Rectangle(x+12, y+18, rect.width-24, 30), 'Waiting for route', 26, rl.WHITE, FontWeight.BOLD,
                alignment_vertical=TextAlignmentVertical.TOP)
    map_rect = rl.Rectangle(x+8, y+61, rect.width-16, rect.height-111)
    rl.draw_rectangle_rec(map_rect, rl.BLACK)
    if self._texture is not None and self.map_ready:
      # A 1:1 crop of the model's frame, centered horizontally with the ego near the bottom.
      width, height = min(map_rect.width, SIZE), min(map_rect.height, SIZE)
      source = rl.Rectangle((SIZE - width) // 2, min(SIZE - height, max(0, EGO[1] + MARKER_MARGIN - height)), width, height)
      target = rl.Rectangle(map_rect.x + (map_rect.width - width) / 2, map_rect.y + map_rect.height - height, width, height)
      rl.draw_texture_pro(self._texture, source, target, rl.Vector2(0, 0), 0, rl.WHITE)
    else:
      self._draw_status(map_rect)
    if self.routing:
      seconds = max(0, instruction.timeRemaining)
      remaining = max(0, instruction.distanceRemaining)
      self._eta_label.set_text(f'{max(1, round(seconds / 60))} min / {format_distance(remaining)}')
      self._eta_label.render(rl.Rectangle(x+9, y+rect.height-45, rect.width-18, 40))

  def _unload_texture(self):
    if self._texture:
      rl.unload_texture(self._texture)
      self._texture = None

  def close(self):
    self._background.close()
    if self._road_font is not None:
      rl.unload_font(self._road_font)
      self._road_font = None
      self._road_chars.clear()
    self._unload_texture()
