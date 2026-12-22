from __future__ import annotations

import math
import time
import raylib_nb as rl
from dataclasses import dataclass
from opendbc.car.hyundai.blinker_test import active_status
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
from openpilot.selfdrive.ui.mici.onroad.lead_brake_panel import LeadBrakePanel
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.hud_layout import (LEFT_CENTER, HEADER_TOP, left_car_box,
                                                        lower_notice_box, gap_bar_boxes, select_road_notice)
from openpilot.selfdrive.ui.mici.onroad.signal_renderer import draw_signal_panel, draw_overtake_advice
from openpilot.selfdrive.ui.mici.onroad.bookmark_transfer import BookmarkTransferBanner
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus, ChestnutState
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.cereal import log

EventName = log.OnroadEvent.EventName

# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'

SET_SPEED_PERSISTENCE = 2.5  # seconds


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 36
  set_speed: int = 112


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)


FONT_SIZES = FontSizes()
COLORS = Colors()


# KYD UI: Show the current navigation turn intent with the local HUD icons.
class TurnIntent(Widget):
  FADE_IN_ANGLE = 30  # degrees

  def __init__(self):
    super().__init__()
    self._pre = False
    self._turn_intent_direction: int = 0

    self._turn_intent_alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    self._turn_intent_rotation_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._txt_turn_intent_left: rl.Texture = gui_app.texture('icons/arrow-right.png', 20, 20, flip_x=True)
    self._txt_turn_intent_right: rl.Texture = gui_app.texture('icons/arrow-right.png', 20, 20)

  def _render(self, _):
    if self._turn_intent_alpha_filter.x > 1e-2:
      turn_intent_texture = self._txt_turn_intent_right if self._turn_intent_direction == 1 else self._txt_turn_intent_left
      src_rect = rl.Rectangle(0, 0, turn_intent_texture.width, turn_intent_texture.height)
      dest_rect = rl.Rectangle(self._rect.x + self._rect.width / 2, self._rect.y + self._rect.height / 2,
                               turn_intent_texture.width, turn_intent_texture.height)

      origin = rl.Vector2(turn_intent_texture.width / 2, self._rect.height / 2)
      color = rl.Color(255, 255, 255, int(255 * self._turn_intent_alpha_filter.x))
      rl.draw_texture_pro(turn_intent_texture, src_rect, dest_rect, origin, self._turn_intent_rotation_filter.x, color)

  def _update_state(self) -> None:
    sm = ui_state.sm

    left = any(e.name == EventName.preLaneChangeLeft for e in sm['onroadEvents'])
    right = any(e.name == EventName.preLaneChangeRight for e in sm['onroadEvents'])
    if left or right:
      # pre lane change
      if not self._pre:
        self._turn_intent_rotation_filter.x = self.FADE_IN_ANGLE if left else -self.FADE_IN_ANGLE

      self._pre = True
      self._turn_intent_direction = -1 if left else 1
      self._turn_intent_alpha_filter.update(1)
      self._turn_intent_rotation_filter.update(0)
    elif any(e.name == EventName.laneChange for e in sm['onroadEvents']):
      self._pre = False
      self._turn_intent_alpha_filter.update(0)

      if self._turn_intent_direction == 0:
        self._turn_intent_rotation_filter.update(0)
      else:
        self._turn_intent_rotation_filter.update(self._turn_intent_direction * self.FADE_IN_ANGLE)
    else:
      self._pre = False
      self._turn_intent_direction = 0
      self._turn_intent_alpha_filter.update(0)
      self._turn_intent_rotation_filter.update(0)


# KYD UI: Compose the KYD assets and display state around the stock alert and torque-bar interfaces.
class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self._set_speed_changed_time: float = 0
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self._engaged: bool = False
    self._chestnut_fade_time: float = 0

    self._can_draw_top_icons = True
    self._show_wheel_critical = False

    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_display: rl.Font = gui_app.font(FontWeight.DISPLAY)

    self._turn_intent = TurnIntent()
    self._bookmark_transfer = BookmarkTransferBanner()
    self._torque_bar = TorqueBar()

    self._txt_wheel: rl.Texture = gui_app.texture('icons_mici/wheel.png', 50, 50)
    self._txt_chestnut: rl.Texture = gui_app.texture('icons_mici/chestnut.png', 60, 44)
    self._txt_chestnut_green: rl.Texture = gui_app.texture('icons_mici/chestnut_green.png', 60, 44)
    self._txt_chestnut_orange: rl.Texture = gui_app.texture('icons_mici/chestnut_orange.png', 75, 44)
    self._chestnut_icon: rl.Texture | None = None


    self.img_width = 90
    self.img_car_width, self.img_car_height = 56, 98
    self.img_speed_bump: rl.Texture = gui_app.texture("addon/img/img_speed_bump.png", self.img_width, self.img_width)
    self.img_car: rl.Texture = gui_app.texture("addon/img/ioniq5_pe.png", self.img_car_width, self.img_car_height)

    self._wheel_alpha_filter = FirstOrderFilter(0, 0.05, 1 / gui_app.target_fps)
    self._wheel_y_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._set_speed_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._chestnut_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

    self.setspeed_changed = False
    self.source_text = ""

  def set_wheel_critical_icon(self, critical: bool):
    """Set the wheel icon to critical or normal state."""
    self._show_wheel_critical = critical

  # KYD UI: expose the Nightly alert hook on the local HUD.
  def set_torque_bar_hidden(self, hidden: bool):
    self._torque_bar.set_hidden(hidden)

  def set_can_draw_top_icons(self, can_draw_top_icons: bool):
    """Set whether to draw the top part of the HUD."""
    self._can_draw_top_icons = can_draw_top_icons

  def drawing_top_icons(self) -> bool:
    # whether we're drawing any top icons currently
    return bool(self._set_speed_alpha_filter.x > 1e-2)

  # KYD UI: Use the local cruise and speed display state.
  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    if sm.recv_frame["carState"] < ui_state.started_frame:
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    controls_state = sm['controlsState']
    car_state = sm['carState']

    v_cruise_cluster = car_state.vCruiseCluster
    set_speed = (
      controls_state.deprecated.vCruise if v_cruise_cluster == 0.0 else v_cruise_cluster
    )
    engaged = sm['selfdriveState'].enabled or ui_state.latEnabled
    source_text = ui_state.desiredSource
    if (set_speed != self.set_speed and engaged) or (engaged and not self._engaged) or (source_text != self.source_text):
      self._set_speed_changed_time = rl.get_time()
      self.source_text = source_text
    if engaged != self._engaged:
      self._chestnut_fade_time = rl.get_time() if engaged else 0
    self._engaged = engaged
    self.set_speed = set_speed
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)

  # KYD UI: Draw the local signal, bookmark, TPMS, gap bars and road notices.
  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""

    # KYD: leave the road horizon clear by stacking transient notices above a low torque arc.
    self._torque_bar.reserve_notice = bool(ui_state.bumpLearningText or ui_state.xSpdType == 4)
    self._torque_bar.render(rect)
    if ui_state.started and self._can_draw_top_icons and not self._show_wheel_critical:
      self._draw_tbt_indicator(rect)

    notice = self._road_notice(rect)
    if self.is_cruise_set:
      self._draw_set_speed(rect, notice is not None)
    else:
      # KYD UI: Release the speed overlay when the current set speed disappears.
      self.setspeed_changed = False
      self._set_speed_alpha_filter.x = 0.

    self._draw_model_source(rect)

    self._draw_lower_left(rect, notice)
    self._draw_navigation_status(rect)
    if ui_state.started:
      self._bookmark_transfer.draw(rect, self._font_bold)
    if (self._can_draw_top_icons and ui_state.started and
        ui_state.sm.valid['kisaNavigation'] and ui_state.sm.alive['kisaNavigation'] and
        0 <= time.monotonic()-ui_state.sm.recv_time['kisaNavigation'] < 1):
      nav = ui_state.sm['kisaNavigation']
      if getattr(nav, 'naviHighway', False):
        now = time.monotonic()
        fresh_plan = (ui_state.sm.valid['longitudinalPlan'] and ui_state.sm.alive['longitudinalPlan'] and
                      0 <= now-ui_state.sm.recv_time['longitudinalPlan'] < .3)
        if fresh_plan:
          plan = ui_state.sm['longitudinalPlan']
          remaining = getattr(plan, 'overtakeCountdown', 0)
          if getattr(plan, 'overtakeAdvised', False):
            draw_overtake_advice(rect, self._font_bold)
          elif remaining in (1, 2, 3):
            draw_overtake_advice(rect, self._font_bold, remaining)
      else:
        draw_signal_panel(rect, self._font_bold, nav.signalDisplay,
                          stopped=ui_state.sm['carState'].standstill)
    if self._can_draw_top_icons and not self.setspeed_changed:
      if not self._show_wheel_critical:
        self._draw_car_stat(rect, compact=notice is not None)
      if ui_state.bumpTarget <= 0 and ui_state.bumpLearningText:
        # A brief result strip, confined to the middle; retain all left-side status icons.
        text = ui_state.bumpLearningText
        for old, new in (("큰 충격 · 다음", "Hard bump: next"), ("부드러움 · 다음", "Smooth: next"),
                         ("목표 유지", "Keep target"), ("노면 충격 저장", "Impact saved")):
          text = text.replace(old, new)
        if not text.isascii():
          text = "Impact saved"
        if not ui_state.is_metric and ('next ' in text or 'target ' in text):
          prefix, speed = text.rsplit(' ', 1)
          # KYD UI: Invalid speed text should still leave the HUD usable.
          try:
            speed_kph = float(speed)
          except ValueError:
            speed_kph = math.nan
          text = f"{prefix} {round(speed_kph * KM_TO_MILE)}" if math.isfinite(speed_kph) else "Impact saved"
        left = rect.x + 93
        width = min(288., rect.width - 183)
        if width >= 90:
          size = 19.
          size *= min(1., (width-8)/max(1., measure_text_cached(self._font_bold, text, size).x))
          measured = measure_text_cached(self._font_bold, text, size)
          rl.draw_rectangle_rounded(rl.Rectangle(left, rect.y+166, width, 34), .2, 8, rl.Color(0, 0, 0, 220))
          pos = rl.Vector2(left+(width-measured.x)/2, rect.y+183-measured.y/2)
          rl.draw_text_ex(self._font_bold, text, pos, size, 0, rl.Color(255, 220, 70, 255))

  # KYD UI: Show NAV, an N/T provider badge, and HWay when present.
  def draw_map_badges(self, rect):
    self._draw_navigation_status(rect, sidebar=True)

  def _draw_navigation_status(self, rect: rl.Rectangle, sidebar=False) -> None:
    if not self._can_draw_top_icons or not ui_state.started or (not sidebar and rect.width < 440):
      return
    sm = ui_state.sm
    fresh = (sm.valid['kisaNavigation'] and sm.alive['kisaNavigation'] and
             sm.recv_frame['kisaNavigation'] >= ui_state.started_frame and
             0 <= time.monotonic()-sm.recv_time['kisaNavigation'] < 1)
    connected = fresh and getattr(sm['kisaNavigation'], 'naviConnected', False)
    highway = connected and sm['kisaNavigation'].naviHighway
    # KYD: omit disconnected navigation without hiding the independent E2E badge.
    badges = [("NAV", 48, True)] if connected else []
    label_size = None
    # Show the selected lateral mode even before longitudinal control engages.
    cs = sm['carState']
    selected = (sm.valid['carState'] and sm.alive['carState'] and
                sm.recv_frame['carState'] >= ui_state.started_frame and
                0 <= time.monotonic()-sm.recv_time['carState'] < .2 and cs.e2eRequested)
    controls_active = (sm.valid['controlsState'] and sm.alive['controlsState'] and
                       sm.recv_frame['controlsState'] >= ui_state.started_frame and
                       0 <= time.monotonic()-sm.recv_time['controlsState'] < .2 and sm['controlsState'].e2eActive)
    if selected and ((cs.latEnabled and cs.e2eMode in (1, 3)) or controls_active):
      # KYD: Keep NAV and E2E aligned regardless of the cluster's gap display.
      label, width = "E2E", 54
      label_size = 24 * min(1., (width-6)/max(1., measure_text_cached(self._font_bold, label, 24).x))
      nav_width = max(48, measure_text_cached(self._font_bold, "NAV", label_size).x+6)
      if connected:
        badges[0] = ("NAV", nav_width, True)
      badges.append((label, width, True))
    source = getattr(sm["kisaNavigation"], "naviSource", "") if connected else ""
    source_letter = {"tmap": "T", "naver-map": "N"}.get(source)
    if source_letter:
      badges.append((source_letter, 28, True))
    if highway:
      badges.append(("HWay", 64, True))
    if not badges:
      return
    if sidebar:
      # KYD: use the space between the speed unit and lead lamps when the map is open.
      cx = rect.x + rect.width - SIDE_PANEL_WIDTH/2
      for label, _, _ in badges:
        if label == 'NAV':
          continue
        provider = label in ('N', 'T')
        size = 21 if label == 'E2E' else 14
        y = rect.y + (85 if label == 'E2E' else 113)
        center = cx + (-25 if provider and highway else 12 if label == 'HWay' and source_letter else 0)
        if provider:
          fill = rl.Color(0, 150, 75, 255) if label == 'N' else rl.Color(40, 120, 230, 255)
          rl.draw_circle_v(rl.Vector2(center, y), 11, fill)
        measure = measure_text_cached(self._font_bold, label, size)
        rl.draw_text_ex(self._font_bold, label, rl.Vector2(center-measure.x/2, y-measure.y/2), size, 0,
                        rl.WHITE if provider else rl.Color(100, 235, 150, 255))
      return
    gap = 4
    total_width = sum(width for _, width, _ in badges) + gap * (len(badges)-1)
    x = rect.x + rect.width/2 - max(total_width/2, total_width-74)
    for text, badge_width, active in badges:
      if label_size is not None and text in ("NAV", "E2E"):
        size = label_size
      else:
        measured = measure_text_cached(self._font_bold, text, 24)
        size = 24 * min(1., (badge_width-6)/max(1., measured.x))
      width = measure_text_cached(self._font_bold, text, size).x
      if text in ("N", "T"):
        fill = rl.Color(0, 150, 75, 255) if text == "N" else rl.Color(40, 120, 230, 255)
        rl.draw_circle_v(rl.Vector2(x+badge_width/2, rect.y+HEADER_TOP+20), 14, fill)
      else:
        rl.draw_rectangle_rounded(rl.Rectangle(x, rect.y+HEADER_TOP, badge_width, 40), .2, 8, rl.Color(0, 0, 0, 190))
      color = rl.WHITE if text in ("N", "T") else rl.Color(100, 235, 150, 255) if active else rl.Color(135, 145, 155, 255)
      rl.draw_text_ex(self._font_bold, text, rl.Vector2(x+(badge_width-width)/2, rect.y+11), size, 0, color)
      x += badge_width + gap

  # KYD UI: Place the active model indicator in the local HUD.
  def _draw_model_source(self, rect: rl.Rectangle) -> None:
    loading = ui_state.chestnut_state == ChestnutState.LOADING
    if loading:
      icon = self._txt_chestnut
      opacity = 0.35 + 0.65 * (0.5 - 0.5 * math.cos(rl.get_time() * 6.0))
    elif ui_state.chestnut_state in (ChestnutState.UNCOMPILED, ChestnutState.FAILED):
      icon = self._txt_chestnut_orange
      opacity = 1.0
    elif ui_state.chestnut_state == ChestnutState.ACTIVE:
      icon = self._txt_chestnut_green
      opacity = 1.0
    else:
      return

    if icon is not self._chestnut_icon:
      self._chestnut_fade_time = rl.get_time()
      self._chestnut_icon = icon
    visible = loading or rl.get_time() - self._chestnut_fade_time < SET_SPEED_PERSISTENCE
    alpha = self._chestnut_alpha_filter.update(visible)
    if alpha < 1e-2:
      return

    pos = rl.Vector2(rect.x + rect.width - 10 - icon.width,
                     rect.y + rect.height - 14 - (self._txt_wheel.height + icon.height) / 2)
    rl.draw_texture_ex(icon, pos, 0.0, 1.0, rl.Color(255, 255, 255, int(255 * opacity * alpha)))

  # KYD UI: Anchor the steering indicator in the lower-left notice position.
  def _draw_steering_wheel(self, rect: rl.Rectangle) -> None:
    wheel_txt = self._txt_wheel

    if self._show_wheel_critical:
      self._wheel_alpha_filter.update(255)
      self._wheel_y_filter.update(0)
    else:
      if ui_state.status == UIStatus.DISENGAGED:
        self._wheel_alpha_filter.update(0)
        self._wheel_y_filter.update(wheel_txt.height / 2)
      else:
        self._wheel_alpha_filter.update(255 * 0.9)
        self._wheel_y_filter.update(0)

    # pos
    pos_x = int(rect.x + 21 + wheel_txt.width / 2)
    pos_y = int(rect.y + rect.height - 14 - wheel_txt.height / 2 + self._wheel_y_filter.x)
    rotation = -ui_state.sm['carState'].steeringAngleDeg

    turn_intent_margin = 25
    self._turn_intent.render(rl.Rectangle(
      pos_x - wheel_txt.width / 2 - turn_intent_margin,
      pos_y - wheel_txt.height / 2 - turn_intent_margin,
      wheel_txt.width + turn_intent_margin * 2,
      wheel_txt.height + turn_intent_margin * 2,
    ))

    src_rect = rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height)
    dest_rect = rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height)
    origin = rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2)

    # KYD UI: use the shared wheel texture and retain the separate critical warning mark.
    wheel_rgb = (255, 115, 0) if self._show_wheel_critical else (255, 255, 255)
    color = rl.Color(*wheel_rgb, int(self._wheel_alpha_filter.x))
    rl.draw_texture_pro(wheel_txt, src_rect, dest_rect, origin, rotation, color)

    if self._show_wheel_critical:
      mark_x = pos_x + wheel_txt.width // 2 + 10
      rl.draw_rectangle_rounded(rl.Rectangle(mark_x - 4, pos_y - 22, 8, 30), 1.0, 8, rl.WHITE)
      rl.draw_circle(mark_x, pos_y + 17, 4, rl.WHITE)

  # KYD UI: Use KYD cruise settings for the temporary set-speed overlay.
  def _draw_set_speed(self, rect: rl.Rectangle, has_notice: bool) -> None:
    """Draw the MAX speed indicator box."""
    alpha = self._set_speed_alpha_filter.update(0 < rl.get_time() - self._set_speed_changed_time < SET_SPEED_PERSISTENCE and
                                                self._can_draw_top_icons and self._engaged)
    if alpha < 1e-2:
      self.setspeed_changed = False
      return
    else:
      self.setspeed_changed = True

    x = rect.x
    y = rect.y

    # draw drop shadow
    circle_radius = 162 // 2
    rl.draw_circle_gradient(rl.Vector2(x + circle_radius, y + circle_radius), circle_radius,
                            rl.Color(0, 0, 0, int(255 / 2 * alpha)), rl.BLANK)

    set_speed_color = rl.Color(255, 255, 255, int(255 * 0.9 * alpha))
    max_color = rl.Color(255, 255, 255, int(255 * 0.9 * alpha))

    set_speed = self.set_speed
    if self.is_cruise_set and not ui_state.is_metric:
      set_speed *= KM_TO_MILE

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(set_speed))
    if 300 <= rect.width < 440:
      # KYD: keep three-digit speed changes and long source names clear of the signal panel.
      target = min(ui_state.desiredSpeed, self.set_speed) if ui_state.has_longitudinal_control or ui_state.camera_scc > 0 else ui_state.vSetDis
      limit = str(int(target)) if ui_state.enabled else CRUISE_DISABLED_CHAR
      source = ui_state.desiredSource if ui_state.desiredSpeed <= self.set_speed else ''
      for value, top, size, ink in ((set_speed_text, 0, 54, set_speed_color), (limit, 54, 45, max_color),
                                    (source, 103, 25, rl.Color(255, 255, 0, int(255*alpha)))):
        if value:
          size *= min(1., 124/max(1., measure_text_cached(self._font_semi_bold, value, size).x))
          rl.draw_text_ex(self._font_semi_bold, value, rl.Vector2(x+7, y+top), size, 0, ink)
      return
    rl.draw_text_ex(
      self._font_display,
      set_speed_text,
      rl.Vector2(x + 7, y - 10),
      FONT_SIZES.set_speed - 30,
      0,
      set_speed_color,
    )

    #max_text = tr("MAX")
    if not (ui_state.has_longitudinal_control or ui_state.camera_scc > 0):
      max_text = str(int(ui_state.vSetDis)) if ui_state.enabled else CRUISE_DISABLED_CHAR
    else:
      max_text = str(int(min(ui_state.desiredSpeed, self.set_speed))) if ui_state.enabled else CRUISE_DISABLED_CHAR
    rl.draw_text_ex(
      self._font_semi_bold,
      max_text,
      rl.Vector2(x + 7, y + FONT_SIZES.set_speed - 55),
      FONT_SIZES.max_speed + 35,
      0,
      max_color,
    )

    # source text
    if ui_state.desiredSpeed <= self.set_speed:
      source_x, source_y = x + 7, y + FONT_SIZES.set_speed
      if has_notice:
        # Keep the original font and leave the entire lower notice free.
        source_x += measure_text_cached(self._font_semi_bold, max_text, FONT_SIZES.max_speed + 35).x + 8
        source_y = y + 76
      source_color = rl.Color(255, 255, 0, int(255 * alpha))
      rl.draw_text_ex(
        self._font_semi_bold,
        ui_state.desiredSource,
        rl.Vector2(source_x, source_y),
        FONT_SIZES.max_speed + 20,
        0,
        source_color,
      )

  # 536 X 240
  # KYD UI: Draw current speed above the right-side brake panel.
  def draw_current_speed_sidebar(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    s = ui_state

    # speed text
    speed_text = str(round(self.speed))
    act_accel = s.aReqValue if not (s.has_longitudinal_control or s.camera_scc > 0) else s.accel

    def clamp(v, lo, hi):
      return lo if v < lo else (hi if v > hi else v)

    gas_opacity = clamp(act_accel * 255, 0, 255)
    brake_opacity = clamp(abs(act_accel * 175), 0, 255)

    if s.brakePress:
      speed_color = rl.Color(255, 0, 0, 255)
    elif s.brakeLights and speed_text == "0":
      speed_color = rl.Color(201, 34, 49, 100)
    elif s.gasPress:
      speed_color = rl.Color(0, 240, 0, 255)
    elif (act_accel < 0 and act_accel > -5.0):
      r = clamp(255 - int(abs(act_accel * 8)), 0, 255)
      g = clamp(255 - int(brake_opacity), 0, 255)
      b = clamp(255 - int(brake_opacity), 0, 255)
      speed_color = rl.Color(r, g, b, 255)
    elif (act_accel > 0 and act_accel < 3.0):
      r = clamp(255 - int(gas_opacity), 0, 255)
      g = clamp(255 - int(act_accel * 10), 0, 255)
      b = clamp(255 - int(gas_opacity), 0, 255)
      speed_color = rl.Color(r, g, b, 255)
    else:
      speed_color = COLORS.WHITE

    sidebar = rl.Rectangle(rect.x+rect.width-SIDE_PANEL_WIDTH, rect.y, SIDE_PANEL_WIDTH, rect.height)
    LeadBrakePanel.draw_speed(sidebar, self.speed, s.is_metric, speed_color)

  def _road_notice(self, rect: rl.Rectangle):
    if self._show_wheel_critical or not self._can_draw_top_icons or lower_notice_box(rect.x, rect.y, rect.height)[3] < 48:
      return None
    s = ui_state
    sm = s.sm
    if (sm.valid['kisaNavigation'] and sm.alive['kisaNavigation'] and
        0 <= time.monotonic()-sm.recv_time['kisaNavigation'] < 1):
      return select_road_notice(s.xSpdType, s.xSpdLimitOrg, s.xSpdLimit, s.xSpdDist, s.bumpTarget, s.bumpDistance)
    return None

  def _draw_lower_left(self, rect: rl.Rectangle, notice) -> None:
    if notice is None:
      if self._show_wheel_critical or not self._can_draw_top_icons or self.setspeed_changed:
        self._draw_steering_wheel(rect)
      return
    s = ui_state
    sm = s.sm
    x, y, w, h = lower_notice_box(rect.x, rect.y, rect.height)
    scale = h/89
    cx = rect.x+LEFT_CENTER
    rl.draw_rectangle_rounded(rl.Rectangle(x,y,w,h), .12, 8, rl.Color(0,0,0,190))

    def text(value, center_x, center_y, size, color, max_width, max_height):
      size *= scale
      measured = measure_text_cached(self._font_bold, value, size)
      size *= min(1., max_width/max(1., measured.x), max_height*scale/max(1., measured.y))
      measured = measure_text_cached(self._font_bold, value, size)
      position = rl.Vector2(center_x-measured.x/2, y+center_y*scale-measured.y/2)
      rl.draw_text_ex(self._font_bold, value, position, size, 0, color)

    target = round(notice.speed*(1 if s.is_metric else KM_TO_MILE))
    if notice.kind == 'CAM':
      radius = 28*scale
      rl.draw_circle(int(cx), int(y+29*scale), radius, rl.RED)
      rl.draw_circle(int(cx), int(y+29*scale), radius*.83, rl.WHITE)
      text(str(target), cx, 29, 46, rl.BLACK, 46*scale, 48)
    else:
      image = self.img_speed_bump
      icon_size = 22*scale
      rl.draw_texture_pro(image, rl.Rectangle(0,0,image.width,image.height),
                          rl.Rectangle(x+4, y+18*scale, icon_size, icon_size), rl.Vector2(0,0), 0, rl.WHITE)
      speed_left = x+6+icon_size
      speed_width = x+w-4-speed_left
      text(str(target), speed_left+speed_width/2, 29, 49, rl.Color(255,220,70,255), speed_width, 52)
    distance = f'{notice.distance:.0f}m' if notice.distance < 1000 else f'{notice.distance/1000:.1f}km'
    text(distance, cx, 73, 30, rl.WHITE, w-8, 30)

    # KYD: Keep the original limit and distance visible
    if notice.kind != 'CAM' or s.xSpdType != 4 or rect.width < 300 or s.bumpLearningText:
      return
    nav = sm['kisaNavigation']
    reason = getattr(nav, 'sectionReason', '')
    if not reason or nav.xSpdType != 4 or nav.xSpdLimitOrg != s.xSpdLimitOrg:
      return
    factor = 1. if s.is_metric else KM_TO_MILE
    average = f'{nav.sectionAverageKph*factor:.1f}' if nav.sectionAverageValid else '--'
    active = getattr(nav, 'sectionSpeedActive', False)
    speed = sm['carState'].vCruiseCluster if active else nav.sectionKph
    preview = str(round(speed*factor)) if 0 < speed < 255 else '--'
    label = 'SET' if active else 'REF'
    left, width = x+w+4, 104
    # KYD: reserve the bottom strip for the torque arc at full deflection.
    y = rect.y+147
    h = 54
    scale = h/89
    center = left+width/2
    rl.draw_rectangle_rounded(rl.Rectangle(left, y, width, h), .12, 8, rl.Color(0, 0, 0, 205))
    text(f'AVG {average}', center, 16, 19, rl.WHITE, width-8, 22)
    text(f'{label} {preview}', center, 44, 22, rl.Color(95, 220, 255, 255), width-8, 25)
    text(reason, center, 72, 18, rl.WHITE, width-8, 21)

  def _fresh_car_state(self):
    sm = ui_state.sm
    if (sm.valid.get("carState", False) and sm.alive["carState"] and
        0 <= time.monotonic() - sm.recv_time["carState"] <= .3):
      return sm["carState"]
    return None

  def _draw_tbt_indicator(self, rect):
    cs = self._fresh_car_state()
    if cs is None:
      return
    # KYD: distinguish a live TBT request from the vehicle's raw lamp phase.
    status = active_status(time.monotonic())
    action = status.get("action")
    if status.get("tbt") is not True or action not in ("left", "right"):
      return
    left = action == "left"
    if (not cs.canValid or cs.leftBlinkerStalk or cs.rightBlinkerStalk or
        (cs.rightBlinkerLamp if left else cs.leftBlinkerLamp)):
      return
    lit = cs.leftBlinkerLamp if left else cs.rightBlinkerLamp
    opacity = 205 if lit or not status.get("lamp_confirmed") else 65
    ink = rl.Color(255, 179, 46, opacity)
    if status.get("lamp_confirmed") is True:
      ink = rl.Color(65, 255, 139, opacity)

    # KYD: flank the torque bar midpoint in the visible camera area, including split map mode.
    dx = -1 if left else 1
    cx = rect.x + rect.width / 2 + 8
    cy = rect.y + rect.height - 27
    # KYD: use a single filled contour per layer so translucent strokes never overlap at the tip.
    for border, color in ((2, rl.Color(4, 13, 21, opacity // 2)), (0, ink)):
      tail, neck, tip = 12-border, 34-border, 52+border*1.5
      shaft, head = 8+border, 18+border*2
      outline = ((neck, 0), (tail, -shaft), (tail, shaft), (neck, shaft), (neck, head),
                 (tip, 0), (neck, -head), (neck, -shaft), (tail, -shaft))
      points = [rl.Vector2(cx+dx*x, cy+dx*y) for x, y in outline]
      rl.draw_triangle_fan(points, len(points), color)

  def _draw_car_stat(self, rect: rl.Rectangle, compact=False) -> None:
    s = ui_state
    cs = self._fresh_car_state()
    fresh = cs is not None
    rotation = -cs.steeringAngleDeg if fresh else 0.
    if not math.isfinite(rotation):
      rotation = 0.
    x, y, w, h = left_car_box(rect.x, rect.y, compact)
    cx = rect.x + LEFT_CENTER
    k = w / 56
    img = self.img_car
    rl.draw_rectangle_rounded(rl.Rectangle(rect.x, rect.y+69, 92, 78 if compact else 165), .14, 6, rl.Color(10, 22, 35, 185))
    rl.draw_texture_pro(img, rl.Rectangle(0, 0, img.width, img.height), rl.Rectangle(x, y, w, h), rl.Vector2(0, 0), 0, rl.WHITE)

    # Display-only steering exaggeration. Rear tires stay parallel to the body.
    cyan = rl.Color(101, 222, 255, 255)
    dark = rl.Color(11, 23, 37, 255)
    angle = math.radians(max(-25., min(25., rotation * .27)))
    for offset, tilt, rim in ((18, angle, cyan), (75, 0., rl.Color(167, 189, 206, 255))):
      dx, dy = math.sin(tilt)*10*k, math.cos(tilt)*10*k
      ty = y+offset*k
      for tx in (cx-26*k, cx+26*k):
        a, b = rl.Vector2(tx+dx, ty-dy), rl.Vector2(tx-dx, ty+dy)
        rl.draw_line_ex(a, b, 11*k, dark)
        rl.draw_line_ex(a, b, 8*k, rim)
        rl.draw_line_ex(rl.Vector2(tx+.86*dx, ty-.86*dy), rl.Vector2(tx-.86*dx, ty+.86*dy), 5*k, dark)

    cy = y+43*k
    self._turn_intent.render(rl.Rectangle(cx-46, cy-20, 92, 40))
    rl.draw_circle(int(cx), int(cy), 19*k, dark)
    wheel = self._txt_wheel
    rl.draw_texture_pro(wheel, rl.Rectangle(0, 0, wheel.width, wheel.height), rl.Rectangle(cx, cy, 36*k, 36*k),
                        rl.Vector2(18*k, 18*k), rotation, rl.WHITE)
    rad = math.radians(rotation)
    rl.draw_circle(round(cx+16*k*math.sin(rad)), round(cy-16*k*math.cos(rad)), 2*k, cyan)

    unit = s.tpmsUnit
    font_size = 22 if compact else 28

    def fmt_val(v):
      if v is None or v == 0 or v == 255:
        return ""
      return f"{int(round(v))}" if unit != 2 else f"{v:.1f}"

    def draw_value(offset_x, offset_y, value):
      if value is None:
        col = rl.Color(255, 255, 255, 210)
        text = ""
      else:
        if (value < 32 and unit != 2) or (value < 2.2 and unit == 2):
          col = rl.Color(255, 200, 0, 210)  # yellow
        elif (value > 45 and unit != 2) or (value > 2.8 and unit == 2):
          col = rl.Color(255, 0, 0, 210)    # red
        else:
          col = rl.Color(0, 255, 0, 210)    # green
        text = fmt_val(value)
      size = font_size * min(1., (24 if compact else 40)/max(1., measure_text_cached(self._font_bold, text, font_size).x))
      tsz = measure_text_cached(self._font_bold, text, size).x
      rl.draw_text_ex(self._font_bold, text, rl.Vector2(offset_x-tsz/2, offset_y), size, 0, col)

    offset = 32 if compact else 25
    front, rear = (74, 118) if compact else (72, 204)
    for tx, f, r in ((cx-offset, s.tpmsPressureFl, s.tpmsPressureRl), (cx+offset, s.tpmsPressureFr, s.tpmsPressureRr)):
      draw_value(tx, rect.y+front, f)
      draw_value(tx, rect.y+rear, r)

    # Lamp coordinates are expressed in the original 40x70 artwork.
    scale = w / 40
    if s.brakeLights:
      for pos in (6, 26):
        rl.draw_rectangle_rounded(rl.Rectangle(x+pos*scale, y+63*scale, 8*scale, 4*scale), .2, 4, rl.Color(255, 38, 36, 255))
    if fresh:
      for active, pos in ((cs.leftBlinkerLamp, 3), (cs.rightBlinkerLamp, 29)):
        if active:
          for row in (4, 57):
            for dx in (0, 4):
              pixel = rl.Rectangle(x+(pos+dx)*scale, y+row*scale, 3.5*scale, 4*scale)
              rl.draw_rectangle_rec(pixel, rl.Color(255, 219, 0, 255))

    if s.autoHold:
      size = 9 if compact else 12
      half = measure_text_cached(self._font_bold, "H", size).x/2
      rl.draw_text_ex(self._font_bold, "H", rl.Vector2(cx-half, y+60*scale), size, 0, rl.Color(0, 255, 0, 230))

    if s.cruise_gap:
      gap_count = max(1, min(4, int(s.cruise_gap)))
      rl.draw_rectangle_rounded(rl.Rectangle(cx-13*k, y+63*k, 26*k, 15*k), .28, 6, dark)
      color = {1: rl.Color(255, 84, 78, 255), 2: rl.Color(255, 211, 55, 255),
               3: rl.Color(65, 255, 139, 255), 4: rl.WHITE}[gap_count]
      for i, box in enumerate(gap_bar_boxes(rect.x, rect.y, compact)):
        ink = color if i < gap_count else rl.Color(59, 68, 77, 255)
        rl.draw_rectangle_rounded(rl.Rectangle(*box), .25, 4, ink)
