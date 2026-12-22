"""Read-only navigation status records for the companion and HUD."""

import math

from openpilot.selfdrive.kisapilot.nav_signal_input import SIGNAL_MOVEMENTS, movement_phase
from openpilot.selfdrive.kisapilot.nav_source import fresh_section_average


def finite_number(value, minimum=None, maximum=None, *, integer=False):
  try:
    number = float(value)
    if not math.isfinite(number):
      return None
    if integer:
      number = int(number)
  except Exception:
    return None
  if (minimum is not None and number < minimum) or (maximum is not None and number > maximum):
    return None
  return number


def _line(label, value):
  return f"{label}: {'' if value is None else value!s}"[:120]


def _seconds(value):
  return finite_number(value, 1, 999, integer=True)


def _signal_panel(payload, *, legacy):
  if legacy:
    labels = ("red", "straight", "left", "right", "uturn")
    keys = ("red", "green", *labels[2:])
    lamps = {label: bool(payload.get(f"{key}LightOn")) for label, key in zip(labels, keys, strict=True)}
    times = {label: _seconds(payload.get(f"{key}LightRemainTime")) for label, key in zip(labels, keys, strict=True)}
    display = [(p.title(), f"{payload.get(f'{p}LightOn')} {payload.get(f'{p}LightRemainTime', '--')}s")
               for p in keys[:3]]
    severity = "stop" if lamps["red"] else "go" if lamps["left"] or lamps["straight"] else "normal"
  else:
    for_phase = {direction: movement_phase(payload, direction) for direction in SIGNAL_MOVEMENTS}
    elapsed = {direction: _seconds(payload.get(f"{direction}_remain_time")) for direction in SIGNAL_MOVEMENTS}
    red_times = [remaining for direction, remaining in elapsed.items()
                 if remaining is not None and for_phase[direction] == "RED_LIGHT_ON"]
    times = {"red": max(red_times, default=None), **elapsed}
    lamps = {"red": bool(red_times), **{direction: phase == "GREEN_LIGHT_ON" for direction, phase in for_phase.items()}}
    display = [(direction.title(), f"{payload.get(direction, '--')} {payload.get(f'{direction}_remain_time', '--')}s")
               for direction in SIGNAL_MOVEMENTS[:3]]
    severity = "stop" if "RED_LIGHT_ON" in for_phase.values() else "go" if any(lamps[d] for d in SIGNAL_MOVEMENTS) else "normal"

  payload_fields = {"distanceM": finite_number(payload.get("distance"), minimum=0, integer=True)}
  payload_fields.update((f"{label}S", number) for label, number in times.items())
  payload_fields.update((f"{label}On", active) for label, active in lamps.items())
  return severity, [("Distance", f"{payload.get('distance', '--')}m"), *display], payload_fields


def _road_panel(info, describe_notice):
  limit_code, additional_code = info.get("nSdiType"), info.get("nSdiPlusType")
  if 22 in (limit_code, additional_code):
    severity = "caution"
  else:
    severity = "warning" if limit_code in (0, 1, 2, 3, 4, 7, 8, 75, 76) else "normal"

  def shown(*keys):
    return " / ".join(str(info.get(key, "--")) for key in keys)

  description = info.get("szNearDirName") or ""
  turn = info.get("szTBTMainText") or description
  lines = [
    ("Road", info.get("szPosRoadName") or description),
    ("Speed", f"{shown('nPosSpeed')} / limit {shown('nRoadLimitSpeed')} km/h"),
    ("TBT", f"{turn}  {shown('nTBTDist')}m type {shown('nTBTTurnType')}"),
    ("SDI", f"{describe_notice(limit_code)}  {shown('nSdiDist')}m limit {shown('nSdiSpeedLimit')}"),
  ]
  if additional_code not in (None, 0, -1):
    lines.append(("SDI+", f"{describe_notice(additional_code)}  {shown('nSdiPlusDist')}m"))
  # KYD: show the same lane sample recorded in navi_guidance_rx.rgdata.
  if "laneStatus" in info:
    distance = finite_number(info.get("nLaneDist"), 0, integer=True)
    remaining = "--" if distance is None else f"{distance}m"
    lines.append(("Lane", f"{shown('laneStatus')} count {shown('nLaneCount')} rec {shown('recommendedLaneNumbers')} dist {remaining}"))
  elif info.get("currentLane") is not None or info.get("nLaneCount") is not None:
    lines.append(("Lane", f"{shown('currentLane')}/{shown('nLaneCount')} rec {shown('recommendedLaneNumbers')}"))
  return severity, lines, finite_number(info.get("nRoadLimitSpeed"), 1, 300, integer=True)


def _route_panel(points):
  if len(points) == 0:
    return [("Route points", 0)]
  entries = [("Route points", len(points))]
  for label, (longitude, latitude) in zip(("First", "Last"), (points[0], points[-1]), strict=True):
    entries.append((label, f"{latitude:.6f}, {longitude:.6f}"))
  return entries


def _crossroad_panel(image):
  dims = 'x'.join(str(image.get(k, '--')) for k in ("imageWidth", "imageHeight"))
  return [
    ("Show", image.get("show")),
    ("Image", f"{dims} {image.get('imageMime', '')}"),
    ("Progress", f"{image.get('totalMeters', '--')}m ratio {image.get('remainRatio', '--')}"),
    ("URL", image.get("imageUrl", "")),
  ]


def debug_record(kind, packet, timestamp, now, normalize_guidance, read_route, describe_notice):
  # KYD: These keys are consumed by existing clients and saved diagnostic logs.
  payload = packet.get(kind) if isinstance(packet, dict) else None
  title, severity, speed, signal = f"NAVI {kind}", "normal", None, None
  if kind in ("route", "vrtx") and isinstance(packet, dict):
    title = "NAVI route"
    rows = _route_panel(read_route(payload))
  elif not isinstance(payload, dict):
    rows = [("Keys", ", ".join(list(packet)[:10]) if isinstance(packet, dict) else "")]
  elif kind == "rgdata":
    severity, rows, speed = _road_panel(normalize_guidance(payload, packet.get("raw_rgdata")), describe_notice)
    average = fresh_section_average(payload.get("_section_average"), now())
    if average is not None:
      rows.append(("Section average", f"{average:.1f} km/h"))
  elif kind in ("sinf", "ssinf"):
    is_legacy = kind == "sinf"
    title = "Traffic light" if is_legacy else "Traffic light detail"
    severity, rows, signal = _signal_panel(payload, legacy=is_legacy)
  elif kind == "complexCrossroad":
    title = "Complex crossroad"
    severity = "caution" if payload.get("show") else "normal"
    rows = _crossroad_panel(payload)
  else:
    rows = [("Keys", ", ".join(list(packet)[:10]))]

  return dict(receivedMono=now(), eventTimeMs=timestamp, type=kind, title=title,
              severity=severity, lines=[_line(label, value) for label, value in rows],
              speedLimitKph=speed, trafficLight=signal)
