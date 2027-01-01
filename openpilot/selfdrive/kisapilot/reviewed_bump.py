"""Bidirectional speed ceiling for a driver-reviewed crossing with an early map marker."""
import base64
import hashlib
import json
import math
from pathlib import Path

from openpilot.selfdrive.kisapilot.bump_learning import offset, relative


def load_reviewed_site(dongle_id):
  # Scope the observation to the source device and avoid plaintext route
  # coordinates in git. Device IDs are not secrets to someone with the log.
  if not dongle_id:
    return None
  try:
    from cryptography.fernet import Fernet, InvalidToken
  except ImportError:
    return None
  try:
    key = base64.urlsafe_b64encode(hashlib.sha256(f"KYDA-reviewed-bump:{dongle_id}".encode()).digest())
    payload = Path(__file__).with_name("bump_ff_8.fernet").read_bytes().strip()
    site = json.loads(Fernet(key).decrypt(payload))
    lat, lon, heading = (float(site[k]) for k in ('lat', 'lon', 'heading'))
    if -90. < lat < 90. and -180. < lon < 180. and 0. <= heading < 360.:
      return dict(lat=lat, lon=lon, heading=heading)
  except (OSError, InvalidToken, TypeError, ValueError, KeyError):
    pass
  return None


class ReviewedBump:
  """Require a live approach. A map change near the crest cannot end it early."""

  def __init__(self, site):
    self.site = site
    self.reset()

  def reset(self):
    self.active = False
    self.reverse = self.crossed_at = None
    self.started = self.last = self.distance = None

  def update(self, now, position, accuracy, speed, nav_distance, target, *, enabled):
    if (not enabled or self.site is None or position is None or
        not all(math.isfinite(x) for x in (now, *position, accuracy, speed, target)) or
        not 0. < accuracy <= 3. or not 0. <= now-position[0] <= .6 or
        not 0. <= speed <= 45./3.6 or target <= 0.):
      self.reset()
      return None
    stamp, lat, lon, heading = position
    lat, lon = offset(lat, lon, heading, speed*(now-stamp))
    # Use the surveyed approach axis so small bearing errors at 80 m
    # do not move the crossing into and out of the lane.
    axis = self.site['heading']
    reverse = abs((heading-axis+180.) % 360.-180.) > 90.
    if reverse:
      axis = (axis+180.) % 360.
    distance, cross = relative(lat, lon, axis, self.site)
    # The opposing approach lies one lane to the left of the original
    # track. Require its own approaching map marker, never a bearing flip.
    in_lane = -5.5 <= cross <= -1.5 if reverse else abs(cross) <= 2.5
    if (abs((heading-axis+180.) % 360.-180.) > 12. or not in_lane or
        not -15. <= distance <= 100. or (self.reverse is not None and self.reverse != reverse) or
        (self.crossed_at is not None and now-self.crossed_at > 1.7)):
      self.reset()
      return None
    if self.last is not None:
      dt = now-self.last
      if not 0. < dt <= .5 or abs(distance-self.distance+dt*speed) > 4. or now-self.started > 25.:
        self.reset()
    if not self.active:
      # Never trigger from coordinates alone, a late fix or a distant next marker.
      if (nav_distance is None or not 0. < nav_distance <= 110. or
          abs(nav_distance-distance) > 16. or distance < 35. or speed < 3.):
        self.reset()
        return None
      if self.started is None:
        self.started = now
      self.active = now-self.started >= .3
    self.reverse = reverse
    self.last, self.distance = now, distance
    if not self.active:
      return None
    # Keep the rear axle and pitch settling interval under the same cap.
    # GPS jitter around zero must never restart the hold.
    if distance <= 0. and self.crossed_at is None:
      self.crossed_at = now
    return min(20., target), max(0., distance)
