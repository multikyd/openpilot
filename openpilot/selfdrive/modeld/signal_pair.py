"""Corroborate a stationary horizontal lamp pair. This is a veto, never a right-of-way signal."""
from itertools import combinations

import numpy as np


def blobs(mask, left, top, wide):
  y, x = np.nonzero(mask)
  if len(x) > 600:
    return None
  result = []
  radius = 5 if wide else 9
  for _ in range(28):
    if not len(x):
      return result
    group = (abs(x-x[0]) <= radius) & (abs(y-y[0]) <= radius)
    if (2 if wide else 10) <= group.sum() <= (30 if wide else 75):
      xx, yy = x[group], y[group]
      w, h = int(np.ptp(xx))+1, int(np.ptp(yy))+1
      if min(w, h) >= (1 if wide else 3) and .5 <= w/h <= 2.:
        result.append((float(xx.mean())*2+left, float(yy.mean())*2+top))
    x, y = x[~group], y[~group]
  return None


def points(frame, stride, y_height, wide):
  # NV12 chroma coordinates on the 1344x760 camera pair.
  left, right, top, bottom = (560, 784, 282, 344) if wide else (400, 944, 152, 320)
  raw = frame.reshape(-1, stride)
  luma = raw[top:bottom:2, left:right:2]
  uv = raw[y_height+top//2:y_height+bottom//2, left:right]
  u, v = uv[:, ::2], uv[:, 1::2]
  return (blobs((v > 166) & (luma > 65), left, top, wide),
          blobs((v < 92) & (u > 125) & (luma > 95), left, top, wide))


def paired(narrow, wide):
  # Require the same spacing and compatible bearings in both views.
  choices = []
  for a, b in combinations(sorted(narrow), 2):
    gap = b[0]-a[0]
    if not (60 <= gap <= 155 and abs(b[1]-a[1]) <= 6):
      continue
    for c, d in combinations(sorted(wide), 2):
      if (abs(d[0]-c[0]-.4*gap) <= 5 and abs(d[1]-c[1]) <= 4 and
          all(abs(q[0]-(672+.4*(p[0]-672))) <= 12 and abs(q[1]-(380+.4*(p[1]-380))) <= 13
              for p, q in ((a, c), (b, d)))):
        choices.append((a, b, c, d))
  return choices[0] if len(choices) == 1 else None


def consistent(old, new, change=False):
  for i in range(4):
    dx = new[i][0]-old[i][0]
    lo, hi = ((14, 42) if i < 2 else (4, 19)) if change else (-4, 4)
    if not lo <= dx <= hi or abs(new[i][1]-old[i][1]) > 5:
      return False
  return all(abs((new[i][0]-old[i][0])-(new[i+1][0]-old[i+1][0])) <= 4 for i in (0, 2))


class SignalPair:
  def __init__(self):
    self.reset()

  def reset(self):
    self.last = self.red = self.green = self.red_start = self.red_last = self.green_start = None
    self.count = 0
    return False

  def update(self, frames, stride, y_height, narrow_ns, wide_ns, stationary):
    if (not stationary or min(narrow_ns, wide_ns) <= 0 or abs(narrow_ns-wide_ns) > 10_000_000 or
        (self.last is not None and not 0 < narrow_ns-self.last <= 85_000_000) or
        stride < 1344 or y_height < 760 or frames.ndim != 2 or frames.shape[0] != 2 or
        frames.shape[1] % stride or frames.shape[1] < stride*(y_height+380)):
      return self.reset()
    self.last = narrow_ns
    r, g = points(frames[0], stride, y_height, False)
    rw, gw = points(frames[1], stride, y_height, True)
    if any(p is None for p in (r, g, rw, gw)):
      return self.reset()
    red = paired(r, rw)
    if red is not None:
      if self.red is None or self.green is not None or not consistent(self.red, red):
        self.red_start, self.red = narrow_ns, red
      self.green = None
      self.count = 0
      self.red_last = narrow_ns
      return False
    # A small wide red can flicker. Preserve history only while both narrow
    # reds and exactly one matching wide red remain. Never count this as green.
    if (self.red is not None and self.green is None and narrow_ns-self.red_last <= 250_000_000 and
        len(r) == 2 and len(rw) == 1 and not g and not gw and
        consistent(self.red, sorted(r)+list(self.red[2:])) and
        any(abs(rw[0][0]-x) <= 4 and abs(rw[0][1]-y) <= 4 for x, y in self.red[2:])):
      return False
    if self.red is None or self.red_last-self.red_start < 750_000_000:
      return self.reset()
    # Reject any residual red near either original lamp, even in one view.
    if any(abs(x-u) < 10 and abs(y-v) < 8 for pts, anchors in ((r, self.red[:2]), (rw, self.red[2:]))
           for x, y in pts for u, v in anchors):
      return self.reset()
    green = paired(g, gw)
    if green is None or not consistent(self.red, green, True):
      return self.reset()
    if self.green is None:
      if narrow_ns-self.red_last > 150_000_000:
        return self.reset()
      self.green, self.green_start = green, narrow_ns
    if not consistent(self.green, green):
      return self.reset()
    self.count += 1
    return self.count >= 5 and 190_000_000 <= narrow_ns-self.green_start < 4_000_000_000
