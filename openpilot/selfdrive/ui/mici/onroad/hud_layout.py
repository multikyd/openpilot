# KYD UI: C4 HUD geometry and advisory selection.
"""Shared geometry for the 536x240 C4 mici HUD, in logical UI pixels."""
from dataclasses import dataclass
import math

HEADER_TOP = 4
LEFT_CENTER = 46  # driver x=16 + width=60 / 2; also TPMS, gap and warning center
SPEED_HEADER_HEIGHT = 70
NAV_STATUS_WIDTH = 148


def left_car_box(x, y, compact=False):
  if compact:
    return (x+LEFT_CENTER-16, y+80, 32, 56)
  return (x+LEFT_CENTER-28, y+104, 56, 98)


def lower_notice_box(x, y, height):
  # Reserve the original camera/bump panel below the compact car.
  return (x+LEFT_CENTER-41, y+149, 82, min(89, max(0, height-151)))


def gap_bar_boxes(x, y, compact=False):
  _, top, width, _ = left_car_box(x, y, compact)
  scale = width / 56
  return tuple((x+LEFT_CENTER-10*scale, top+(65+i*3)*scale, 20*scale, 2*scale) for i in range(4))


def signal_box(x, y, width):
  # The NAV/HWay badge group ends at video center + 74. Keep an 8px gap.
  if width < 300:
    return None
  if width < 440:
    # KYD: badges move to the speed strip, leaving the right header for signals.
    w = min(158., width-152)
    return (x+width-w-8, y+HEADER_TOP, w, 74*w/232)
  available = width/2-NAV_STATUS_WIDTH/2-8-20
  w = min(190., available)
  return (x+width-20-w, y+HEADER_TOP, w, 74*w/232)


@dataclass(frozen=True)
class RoadNotice:
  kind: str
  speed: float
  distance: float


def select_road_notice(kind, original_limit, target_limit, distance, bump_target, bump_distance):
  def valid(speed, dist):
    return math.isfinite(speed) and math.isfinite(dist) and speed > 0 and dist >= 0
  candidates = []
  if kind == 22:
    if valid(target_limit, distance) and distance > 0:
      candidates.append(RoadNotice('BUMP', target_limit, distance))
  elif valid(original_limit, distance) and original_limit > 20 and distance > 0:
    candidates.append(RoadNotice('CAM', original_limit, distance))
  if valid(bump_target, bump_distance):
    candidates.append(RoadNotice('BUMP', bump_target, bump_distance))
  return min(candidates, key=lambda n: (n.distance, n.kind != 'BUMP')) if candidates else None

# KYD: the hit area follows the currently rendered panel or compact instruction.
def map_target(x, y, width, height, side, panel_width):
  if panel_width:
    return (x+width-side-panel_width, y, panel_width, height)
  return (x+width-side, y+SPEED_HEADER_HEIGHT, side, 62)


def inside_target(target, point):
  if target is None or point is None:
    return False
  x, y, w, h = target
  return x <= point.x < x+w and y <= point.y < y+h
