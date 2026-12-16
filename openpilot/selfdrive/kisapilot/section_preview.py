import math


EXTRA_KPH = {30: 3, 40: 3, 50: 3, 60: 3, 70: 3, 80: 3, 90: 5, 100: 7, 110: 10, 120: 10}


def lead_blocks_section_target(radar, target_kph):
  # KYD: A lead must be pulling away and already faster than the requested target.
  target_ms = target_kph / 3.6
  return any(lead.present and not (getattr(lead, "vRel", 0.) > 0. and
                                  math.isfinite(getattr(lead, "vLeadK", 0.)) and lead.vLeadK >= target_ms)
             for lead in (radar.leadOne, radar.leadTwo))


def section_preview(nav, sm, now, candidates, camera_ahead, *, section_active=False):
  limit = nav.xSpdLimitOrg
  if nav.xSpdType != 4 or nav.xSpdDist <= 0 or limit not in EXTRA_KPH:
    return 0., ""
  if not nav.sectionAverageValid or not math.isfinite(nav.sectionAverageKph) or nav.sectionAverageKph <= 0.:
    return 0., "NO AVG"
  for channel in ("carState", "radarState"):
    if not (sm.valid[channel] and sm.alive[channel] and 0. <= now-sm.recv_time[channel] < .3):
      return 0., "STALE"

  cs, radar = sm["carState"], sm["radarState"]
  target, reason = limit, "AVG OK"
  if camera_ahead or (cs.speedLimit > 0 and cs.speedLimitDistance > 0):
    reason = "CAM"
  elif nav.sectionAverageKph < limit:
    extra = EXTRA_KPH[limit]
    if lead_blocks_section_target(radar, limit + extra):
      reason = "LEAD"
    else:
      target += extra
      reason = f"+{extra}"

  # Replace only the section ceiling in this independent comparison.
  for speed, source in candidates:
    if source != "section" and math.isfinite(speed) and speed < target:
      target, reason = max(0., speed), source.upper()
  # The cruise helper retains the operator ceiling while a bench cap is active.
  if not section_active and 0 < cs.vCruise < target:
    target, reason = cs.vCruise, "SET"
  return float(target), reason
