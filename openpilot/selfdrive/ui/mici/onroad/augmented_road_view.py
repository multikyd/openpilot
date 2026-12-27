import time  # KYD UI: blinker-test tap cancellation uses monotonic time.
import numpy as np
import raylib_nb as rl
from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car.hyundai.blinker_test import cancel_active  # KYD UI
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.kisapilot.drive_monitor import ScreenCapture
from openpilot.selfdrive.ui.mici.onroad.alert_renderer import AlertRenderer
from openpilot.selfdrive.ui.mici.onroad.driver_state import DriverStateRenderer
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import HudRenderer
from openpilot.selfdrive.ui.mici.onroad.hud_layout import inside_target, map_target
from openpilot.selfdrive.ui.mici.onroad.model_renderer import ModelRenderer
from openpilot.selfdrive.ui.mici.onroad.navigation import NavigationPanel, PANEL_WIDTH, external_guidance, preview_points
# KYD UI: The right sidebar and lead tracking overlay replace the stock confidence ball.
from openpilot.selfdrive.ui.mici.onroad.lead_brake_panel import LeadBrakePanel
from openpilot.selfdrive.ui.onroad.brake_light_overlay import BrakeLightOverlay
from openpilot.selfdrive.ui.mici.onroad.cameraview import CameraView
from openpilot.system.ui.lib.application import FontWeight, gui_app, MousePos, MouseEvent, TextAlignment, TextAlignmentVertical
from openpilot.system.ui.widgets.label import UnifiedLabel
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import BounceFilter, FirstOrderFilter
from openpilot.common.transformations.camera import DEVICE_CAMERAS, DeviceCameraConfig, view_frame_from_device_frame
from openpilot.common.transformations.orientation import rot_from_euler
from enum import IntEnum

OpState = log.SelfdriveState.OpenpilotState
VisualAlert = car.CarControl.HUDControl.VisualAlert
DM_ALERTS = ('driverDistracted2', 'driverDistracted3')
UNCOLORED_ALERTS = ('brakeHold', 'resumeRequired', 'laneChangeBlocked', 'driverUnresponsive1', 'driverUnresponsive2', 'driverUnresponsive3')
DM_ICON_LEFT = 16
CALIBRATED = log.ExtrinsicsCalibration.Status.calibrated
NARROW_ROAD_CAM = VisionStreamType.VISION_STREAM_NARROW_ROAD
WIDE_CAM = VisionStreamType.VISION_STREAM_WIDE_ROAD
DEFAULT_DEVICE_CAMERA = DEVICE_CAMERAS["tici", "ar0231"]


class BookmarkState(IntEnum):
  HIDDEN = 0
  DRAGGING = 1
  TRIGGERED = 2

WIDE_CAM_MAX_SPEED = 5.0  # m/s (11 mph)
ROAD_CAM_MIN_SPEED = 10.0  # m/s (22 mph)

CAM_Y_OFFSET = 20


class BookmarkIcon(Widget):
  PEEK_THRESHOLD = 150 # If icon peeks out this much, snap it fully visible
  FULL_VISIBLE_OFFSET = 200  # How far onscreen when fully visible
  HIDDEN_OFFSET = -50  # How far offscreen when hidden

  def __init__(self, bookmark_callback):
    super().__init__()
    self._bookmark_callback = bookmark_callback
    self._icon = gui_app.texture("icons_mici/onroad/bookmark.png", 180, 180)
    self._filled_icon = gui_app.texture("icons_mici/onroad/bookmark_fill.png", 180, 180)
    self._offset_filter = BounceFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._active_alpha = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

    # State
    self._interacting = False
    self._state = BookmarkState.HIDDEN
    self._swipe_start_x = 0.0
    self._swipe_current_x = 0.0
    self._is_swiping = False
    self._is_swiping_left: bool = False
    self._triggered_time: float = 0.0
    self._triggered_duration = 1.5
    self._swipe_expired = False

  def is_swiping_left(self) -> bool:
    """Check if currently swiping left (for scroller to disable)."""
    return self._is_swiping_left

  def interacting(self):
    interacting, self._interacting = self._interacting, False
    return interacting

  def _update_state(self):
    if self._state == BookmarkState.TRIGGERED and rl.get_time() - self._triggered_time >= self._triggered_duration:
      self._state = BookmarkState.HIDDEN
      self._swipe_expired = self._is_swiping

    swipe_offset = self._swipe_start_x - self._swipe_current_x
    armed = self._state == BookmarkState.DRAGGING and swipe_offset > self.PEEK_THRESHOLD
    if self._state == BookmarkState.DRAGGING:
      # Snap to the released position when armed, while allowing further dragging or cancellation.
      if armed:
        swipe_offset += self.FULL_VISIBLE_OFFSET - self.PEEK_THRESHOLD
      swipe_offset = min(swipe_offset, self.FULL_VISIBLE_OFFSET + 50)
      self._offset_filter.update(swipe_offset)

    elif self._state == BookmarkState.TRIGGERED:
      # Let another left swipe move the same bookmark.
      offset = self.FULL_VISIBLE_OFFSET
      if self._is_swiping and self._is_swiping_left:
        offset += min(swipe_offset, 50)
      self._offset_filter.update(offset)

    elif self._state == BookmarkState.HIDDEN:
      self._offset_filter.update(self.HIDDEN_OFFSET)

      if self._offset_filter.x < 1e-3:
        self._interacting = False

    self._active_alpha.update(float(armed or self._state == BookmarkState.TRIGGERED))

  def _handle_mouse_event(self, mouse_event: MouseEvent):
    if not ui_state.started:
      return

    if mouse_event.left_pressed:
      if self._state == BookmarkState.TRIGGERED:
        self._triggered_time = rl.get_time()
        self._triggered_duration = 0.5

      # Store relative position within widget
      self._swipe_start_x = mouse_event.pos.x
      self._swipe_current_x = mouse_event.pos.x
      self._is_swiping = True
      self._is_swiping_left = False
      self._swipe_expired = False

    elif mouse_event.left_down and self._is_swiping:
      self._swipe_current_x = mouse_event.pos.x
      swipe_offset = self._swipe_start_x - self._swipe_current_x
      self._is_swiping_left = swipe_offset > 0
      if self._is_swiping_left:
        self._interacting = True
        if self._state == BookmarkState.HIDDEN and not self._swipe_expired:
          self._state = BookmarkState.DRAGGING

    elif mouse_event.left_released:
      if self._is_swiping and self._state == BookmarkState.DRAGGING:
        swipe_distance = self._swipe_start_x - self._swipe_current_x

        # If peeking past threshold, transition to animating to fully visible and bookmark
        if swipe_distance > self.PEEK_THRESHOLD:
          self._state = BookmarkState.TRIGGERED
          self._triggered_time = rl.get_time()
          self._triggered_duration = 1.5
          self._bookmark_callback()
        else:
          # Otherwise, transition back to hidden
          self._state = BookmarkState.HIDDEN

      # Reset swipe state
      self._is_swiping = False
      self._is_swiping_left = False

  def _render(self, _):
    """Render the bookmark icon."""
    if self._offset_filter.x > 0:
      icon_x = self.rect.x + self.rect.width - round(self._offset_filter.x)
      icon_y = self.rect.y + (self.rect.height - self._icon.height) / 2  # Vertically centered
      for icon, alpha in ((self._icon, 1.0 - self._active_alpha.x), (self._filled_icon, self._active_alpha.x)):
        rl.draw_texture_ex(icon, rl.Vector2(icon_x, icon_y), 0.0, 1.0, rl.Color(255, 255, 255, round(255 * alpha)))


class AugmentedRoadView(CameraView):
  def __init__(self, bookmark_callback=None, stream_type: VisionStreamType = VisionStreamType.VISION_STREAM_NARROW_ROAD):
    super().__init__("camerad", stream_type)
    self._bookmark_callback = bookmark_callback
    self._set_placeholder_color(rl.BLACK)

    self.device_camera: DeviceCameraConfig | None = None
    self.view_from_calib = view_frame_from_device_frame.copy()
    self.view_from_wide_calib = view_frame_from_device_frame.copy()

    self._matrix_cache_key: tuple | None = None
    self._cached_matrix: np.ndarray | None = None
    self._content_rect = rl.Rectangle()
    self._last_click_time = 0.0

    # Bookmark icon with swipe gesture
    self._bookmark_icon = BookmarkIcon(bookmark_callback)

    self._navigation = NavigationPanel()
    self._model_renderer = ModelRenderer()
    self._monitor = ScreenCapture()
    # KYD UI: re-use the displayed camera and calibration for the tracked lead outline.
    self._brake_light_overlay = BrakeLightOverlay()
    self._hud_renderer = HudRenderer()
    self._alert_renderer = AlertRenderer()
    # KYD UI: retain the camera-overlay DM icon and the right-hand lead/brake strip.
    self._driver_state_renderer = DriverStateRenderer()
    self._lead_brake_panel = LeadBrakePanel()
    self._map_hidden = False
    self._map_target = None
    self._pressed_target = None
    self._touch_press: MousePos | None = None
    self._touch_dragged = False

    # KYD UI: keep the full-width, centered offroad message.
    self._offroad_label = UnifiedLabel("start the car to\nuse openpilot", 54, FontWeight.DISPLAY,
                                       text_color=rl.Color(255, 255, 255, int(255 * 0.9)),
                                       alignment=TextAlignment.CENTER,
                                       alignment_vertical=TextAlignmentVertical.MIDDLE)

    self._fade_texture = gui_app.texture("icons_mici/onroad/onroad_fade.png")

  def is_swiping_left(self) -> bool:
    """Check if currently swiping left (for scroller to disable)."""
    return self._bookmark_icon.is_swiping_left()

  # KYD UI: Use the local offroad message layout.
  def _update_state(self):
    super()._update_state()

    # update offroad label
    if ui_state.panda_type == log.PandaState.PandaType.unknown:
      self._offroad_label.set_text("system booting")
    elif ui_state.ignition and not ui_state.started:
      self._offroad_label.set_text("openpilot can't start\ncheck alerts")
    else:
      self._offroad_label.set_text("start the car to\nuse openpilot")

  # KYD UI: Preserve the local swipe/bookmark and tap handling.
  def _handle_mouse_press(self, mouse_pos: MousePos):
    self._pressed_target = self._map_target if inside_target(self._map_target, mouse_pos) else None
    self._touch_press = mouse_pos
    self._touch_dragged = False
    super()._handle_mouse_press(mouse_pos)

  def _handle_mouse_event(self, event: MouseEvent):
    if self._touch_press is not None and (abs(event.pos.x-self._touch_press.x) > 10 or
                                         abs(event.pos.y-self._touch_press.y) > 10):
      self._touch_dragged = True
    super()._handle_mouse_event(event)

  def _handle_mouse_release(self, mouse_pos: MousePos):
    # A swipe remains a bookmark gesture, never a camera click.
    bookmark = self._bookmark_icon.interacting()
    self._touch_press = None
    target, self._pressed_target = self._pressed_target, None
    if self._touch_dragged or (ui_state.started and cancel_active(time.monotonic())):
      return
    if target is not None:
      # KYD: consume the tap here so it cannot also open the home screen.
      if target == self._map_target and inside_target(target, mouse_pos):
        self._map_hidden = not self._map_hidden
        self._map_target = None
      return
    if not bookmark and not inside_target(self._map_target, mouse_pos):
      super()._handle_mouse_release(mouse_pos)

  def _render(self, rect: rl.Rectangle):
    # KYD UI: render the centered offroad message and clear the last lead.
    self._map_target = None
    if not ui_state.started:
      self._map_hidden = False
      self._driver_state_renderer.set_warning(False)
      self._driver_state_renderer.set_show_under_alerts(False)
      self._alert_renderer.set_left_text_inset(0)
      self._brake_light_overlay.clear()
      rl.draw_rectangle_rec(rect, rl.BLACK)
      self._offroad_label.render(rect)
      return

    self._switch_stream_if_needed(ui_state.sm)

    # Update calibration before rendering
    self._update_calibration()

    alert_to_render, animating_out = self._alert_renderer.will_render()
    # KYD: keep the speed sidebar visible and give alerts the full camera area.
    external = None
    if ui_state.started and alert_to_render is None:
      external = external_guidance(ui_state.sm, ui_state.started_frame, time.monotonic())
    panel_width = 0
    if external is not None:
      if preview_points(external.naviPaths):
        panel_width = 0 if self._map_hidden else 156
        self._map_target = map_target(rect.x, rect.y, rect.width, rect.height, SIDE_PANEL_WIDTH, panel_width)
    elif ui_state.navigation_enabled and ui_state.nav_destination_set and alert_to_render is None:
      panel_width = PANEL_WIDTH
    content_width = rect.width - SIDE_PANEL_WIDTH - panel_width
    if content_width <= 0 or rect.height <= 0:
      return
    self._content_rect = rl.Rectangle(rect.x, rect.y, content_width, rect.height)

    # Enable scissor mode to clip all rendering within content rectangle boundaries
    # This creates a rendering viewport that prevents graphics from drawing outside the border
    rl.begin_scissor_mode(
      int(self._content_rect.x),
      int(self._content_rect.y),
      int(self._content_rect.width),
      int(self._content_rect.height)
    )

    # KYD UI: release the clipping region even if an overlay fails.
    try:
      # Render the base camera view
      super()._render(self._content_rect)

      # Draw all UI overlays
      self._model_renderer.render(self._content_rect)
      # KYD UI: draw the vehicle outline between the model path and the HUD.
      self._render_lead_outline(self._content_rect)

      # Fade out bottom of overlays for looks
      rl.draw_texture_ex(self._fade_texture, rl.Vector2(self._content_rect.x, self._content_rect.y), 0.0, 1.0, rl.WHITE)

      self._hud_renderer.set_can_draw_top_icons(alert_to_render is None)
      # critical alerts show a warning icon where the torque bar is
      self._hud_renderer.set_torque_bar_hidden(alert_to_render is not None and alert_to_render.status == log.SelfdriveState.AlertStatus.critical)
      showing = alert_to_render is not None and not animating_out
      event = alert_to_render.alert_type.split('/')[0] if alert_to_render is not None else ''
      warning = showing and event not in UNCOLORED_ALERTS and (
        alert_to_render.status != log.SelfdriveState.AlertStatus.normal or
        alert_to_render.visual_alert == VisualAlert.steerRequired
      )
      dm_alert = event in DM_ALERTS and (ui_state.status != UIStatus.DISENGAGED or ui_state.always_on_dm)
      dm_warning = warning and dm_alert
      self._hud_renderer.set_wheel_critical_icon(warning and event not in DM_ALERTS)
      self._driver_state_renderer.set_warning(dm_warning)
      self._driver_state_renderer.set_show_under_alerts(dm_warning)
      # KYD UI: reserve text space beside the camera-overlay DM icon through the alert fade.
      self._alert_renderer.set_left_text_inset(DM_ICON_LEFT + self._driver_state_renderer.rect.width + 8 if dm_alert else 0)
      self._render_left_panel(self._content_rect, draw_dm=not dm_warning)
      self._alert_renderer.render(self._content_rect)
      self._hud_renderer.render(self._content_rect)
      if dm_warning:
        self._render_driver_state(self._content_rect)

      # Draw fake rounded border
      rl.draw_rectangle_rounded_lines_ex(self._content_rect, 0.2 * 1.02, 10, 50, rl.BLACK)
    finally:
      rl.end_scissor_mode()

    if panel_width:
      panel = rl.Rectangle(self._content_rect.x + self._content_rect.width, rect.y, panel_width, rect.height)
      if external is not None:
        self._navigation.render_external(panel, external)
        self._hud_renderer.draw_map_badges(rect)
      else:
        self._navigation.render(panel)

    # KYD UI: draw speed and lead/brake state outside the camera clipping region.
    self._hud_renderer.draw_current_speed_sidebar(rect)
    self._lead_brake_panel.render(rect, ui_state.sm, self._brake_light_overlay)
    if external is not None and not panel_width:
      self._navigation.render_compact(rect, external)
    self._bookmark_icon.render(rect)
    self._monitor.capture(self, rect, ui_state.sm, lambda: rl.cpu.screen(), alert_to_render is not None or animating_out)

  # KYD UI: use the projection of whichever road camera is on screen.
  def _render_lead_outline(self, rect: rl.Rectangle):
    if self.device_camera is None:
      self._brake_light_overlay.clear()
      return

    wide = self.stream_type == WIDE_CAM
    camera = self.device_camera.wide_road if wide else self.device_camera.narrow_road
    calibration = self.view_from_wide_calib if wide else self.view_from_calib
    self._brake_light_overlay.render(self, rect, ui_state.sm, camera, calibration, self.stream_type)

  # KYD UI: Anchor driver monitoring over the video.
  def _render_left_panel(self, rect: rl.Rectangle, draw_dm: bool):
    draw_left_widgets = not self._hud_renderer.drawing_top_icons()
    if draw_dm:
      self._driver_state_renderer.set_should_draw(draw_left_widgets and (ui_state.status != UIStatus.DISENGAGED or ui_state.always_on_dm))
      self._driver_state_renderer.set_position(rect.x + DM_ICON_LEFT, rect.y + 4)
      self._driver_state_renderer.render()

  def _render_driver_state(self, rect: rl.Rectangle):
    self._driver_state_renderer.set_should_draw(True)
    self._driver_state_renderer.set_position(rect.x + DM_ICON_LEFT, rect.y + 4)
    self._driver_state_renderer.render()

  # KYD UI: Release the lead detector along with the camera and navigation widgets.
  def close(self):
    if hasattr(self, "_brake_light_overlay"):
      self._brake_light_overlay.close()
    if hasattr(self, "_navigation"):
      self._navigation.close()
    super().close()

  def _switch_stream_if_needed(self, sm):
    if sm['carParams'].openpilotLongitudinalControl and WIDE_CAM in self.available_streams:
      v_ego = sm['carState'].vEgo
      if v_ego < WIDE_CAM_MAX_SPEED:
        target = WIDE_CAM
      elif v_ego > ROAD_CAM_MIN_SPEED:
        target = NARROW_ROAD_CAM
      else:
        # Hysteresis zone - keep current stream
        target = self.stream_type
    else:
      target = NARROW_ROAD_CAM

    if self.stream_type != target:
      self.switch_stream(target)

  def _update_calibration(self):
    # Update device camera if not already set
    sm = ui_state.sm
    if not self.device_camera and sm.seen['narrowRoadCameraState'] and sm.seen['deviceState']:
      # KYD UI: an unknown camera config can still use the default projection.
      camera_key = (str(sm['deviceState'].deviceType), str(sm['narrowRoadCameraState'].sensor))
      self.device_camera = DEVICE_CAMERAS.get(camera_key)

    # Check if camera calibration data is available and valid
    if not (sm.updated["extrinsicsCalibration"] and sm.valid['extrinsicsCalibration']):
      return

    calib = sm['extrinsicsCalibration']
    if len(calib.rpyCalib) != 3 or calib.calStatus != CALIBRATED:
      return

    # Update view_from_calib matrix
    device_from_calib = rot_from_euler(calib.rpyCalib)
    self.view_from_calib = view_frame_from_device_frame @ device_from_calib

    # Update wide calibration if available
    if hasattr(calib, 'wideFromDeviceEuler') and len(calib.wideFromDeviceEuler) == 3:
      wide_from_device = rot_from_euler(calib.wideFromDeviceEuler)
      self.view_from_wide_calib = view_frame_from_device_frame @ wide_from_device @ device_from_calib

  def _calc_frame_matrix(self, rect: rl.Rectangle) -> np.ndarray:
    # Get camera configuration
    device_camera = self.device_camera or DEFAULT_DEVICE_CAMERA
    is_wide_camera = self.stream_type == WIDE_CAM
    intrinsic = device_camera.wide_road.intrinsics if is_wide_camera else device_camera.narrow_road.intrinsics
    calibration = self.view_from_wide_calib if is_wide_camera else self.view_from_calib
    if is_wide_camera:
      zoom = 0.7 * 1.5
    else:
      zoom = np.interp(ui_state.sm['carState'].vEgo, [10, 30], [0.8, 1.0])

    # KYD UI: match the cache to the exact viewport, active camera and calibration.
    cache_key = (ui_state.sm.recv_frame['extrinsicsCalibration'], self._content_rect.x, self._content_rect.y,
                 self._content_rect.width, self._content_rect.height, self.stream_type, zoom,
                 id(device_camera), id(calibration))
    if cache_key == self._matrix_cache_key and self._cached_matrix is not None:
      return self._cached_matrix

    # Calculate transforms for vanishing point
    inf_point = np.array([1000.0, 0.0, 0.0])
    calib_transform = intrinsic @ calibration
    kep = calib_transform @ inf_point

    # Calculate center points and dimensions
    w, h = self._content_rect.width, self._content_rect.height
    cx, cy = intrinsic[0, 2], intrinsic[1, 2]

    # Ensure zoom views the whole area
    zoom = max(zoom, w / (2 * cx), h / (2 * cy))

    # Calculate max allowed offsets with margins
    margin = 5
    max_x_offset = max(0.0, cx * zoom - w / 2 - margin)
    max_y_offset = max(0.0, cy * zoom - h / 2 - margin)

    # Calculate and clamp offsets to prevent out-of-bounds issues
    try:
      if abs(kep[2]) > 1e-6:
        x_offset = np.clip((kep[0] / kep[2] - cx) * zoom, -max_x_offset, max_x_offset)
        y_offset = np.clip((kep[1] / kep[2] - cy) * zoom + CAM_Y_OFFSET, -max_y_offset, max_y_offset)
      else:
        x_offset, y_offset = 0, 0
    except (ZeroDivisionError, OverflowError):
      x_offset, y_offset = 0, 0

    # Cache the computed transformation matrix to avoid recalculations
    self._cached_matrix = np.array([
      [zoom * 2 * cx / w, 0, -x_offset / w * 2],
      [0, zoom * 2 * cy / h, -y_offset / h * 2],
      [0, 0, 1.0]
    ])

    # built without rect.x/y so cache stays hot during scroll. ModelRenderer adds offset at draw time
    video_transform = np.array([
      [zoom, 0.0, (w / 2 - x_offset) - (cx * zoom)],
      [0.0, zoom, (h / 2 - y_offset) - (cy * zoom)],
      [0.0, 0.0, 1.0]
    ])
    self._model_renderer.set_transform(video_transform @ calib_transform)
    self._matrix_cache_key = cache_key

    return self._cached_matrix


if __name__ == "__main__":
  gui_app.init_window("OnRoad Camera View")
  road_camera_view = AugmentedRoadView(lambda: None, stream_type=NARROW_ROAD_CAM)
  print("***press space to switch camera view***")
  try:
    for _ in gui_app.render():
      ui_state.update()
      if rl.is_key_released(rl.KeyboardKey.KEY_SPACE):
        if WIDE_CAM in road_camera_view.available_streams:
          stream = NARROW_ROAD_CAM if road_camera_view.stream_type == WIDE_CAM else WIDE_CAM
          road_camera_view.switch_stream(stream)
      road_camera_view.render(rl.Rectangle(0, 0, gui_app.width, gui_app.height))
  finally:
    road_camera_view.close()
