"""Projected geometry for the selected phone navigation session."""
import math

import numpy as np

from openpilot.selfdrive.kisapilot.nav_route import vehicle_coordinates


class RoutePreview:
  """Keep a local route cursor and send only the visible part to the HUD."""

  def __init__(self, points):
    self.points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    self.geometry = ()
    self.error_m = math.inf
    self.origin = (0., 0.)
    self.cursor = None
    self.previous = None
    self.preview = ""

  def project(self, lon, lat, heading):
    if (len(self.points) < 2 or not all(map(math.isfinite, (lon, lat, heading))) or
        not (-180 <= lon <= 180 and -90 <= lat <= 90) or (lon == 0 and lat == 0)):
      return ""
    if self.previous == (lon, lat, heading):
      return self.preview

    # KYD: search near the preceding fix first so a crossing cannot skip to a later leg.
    scale = np.array([111_320 * math.cos(math.radians(lat)), 111_320])
    location = np.array([lon, lat])
    start = max(0, self.cursor - 3) if self.cursor is not None else 0
    stop = start + 128 if self.cursor is not None else len(self.points)
    xy = (self.points[start:stop] - location) * scale
    legs = np.diff(xy, axis=0)
    lengths = np.einsum("ij,ij->i", legs, legs)
    fraction = np.clip(-np.einsum("ij,ij->i", xy[:-1], legs) / np.maximum(lengths, 1e-9), 0., 1.)
    offsets = xy[:-1] + legs * fraction[:, None]
    distance = np.hypot(*offsets.T)
    i = int(distance.argmin())
    if distance[i] > 50.:
      self.cursor = self.previous = None
      return ""
    self.error_m = float(distance[i])
    self.geometry = ()
    self.cursor = start + i
    self.previous = (lon, lat, heading)
    self.preview = ""
    # Preserve the app's bends, including the turn immediately after a long straight.
    ahead = self.points[self.cursor + 1:self.cursor + 513]
    origin = self.points[self.cursor] + fraction[i] * (ahead[0] - self.points[self.cursor])
    self.origin = tuple(map(float, origin))
    local = vehicle_coordinates(ahead, origin, heading)
    prev = (0., 0.)
    path = [(0., 0., 0.)]
    travel = 0.
    for forward, right in local:
      pos = (forward, right)
      length = math.dist(pos, prev)
      if length < .1:
        continue
      if travel + length >= 450.:
        a, b, _ = path[-1]
        t = (450. - travel) / length
        path.append((a + t * (forward - a), b + t * (right - b), 450.))
        break
      travel += length
      path.append((forward, right, travel))
      prev = pos
    if len(path) > 1:
      # KYD: use unrounded coordinates before simplifying the HUD line.
      self.geometry = path
      if len(path) > 96:
        path = [path[j] for j in np.linspace(0, len(path)-1, 96, dtype=int)]
      self.preview = ";".join(f"{x:.1f},{y:.1f},{d:.1f}" for x, y, d in path)
    return self.preview
