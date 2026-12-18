"""Offline paired lamp transition measurements. Never publishes vehicle commands."""
import itertools
import numpy as np


def lamps(mask):
  # Group bright pixels including disconnected halos around overexposed cores.
  y, x = np.nonzero(mask)
  if len(x) > 4000:
    return None
  result = []
  while len(x):
    group = (abs(x-x[0]) <= 14) & (abs(y-y[0]) <= 18)
    if 32 <= group.sum() <= 260:
      xx, yy = x[group], y[group]
      w, h = np.ptp(xx)+1, np.ptp(yy)+1
      if 6 <= w <= 19 and 6 <= h <= 19 and .6 <= w/h <= 1.6:
        result.append((float(xx.mean()), float(yy.mean())))
    x, y = x[~group], y[~group]
  return sorted(result)


def candidates(rgb):
  if rgb.shape != (760, 1344, 3) or rgb.dtype != np.uint8:
    return None
  r, g, b = rgb[112:344, 336:1008].astype(np.int16).transpose(2, 0, 1)
  red = lamps((r > 170) & (r-g > 60) & (r-b > 55))
  green = lamps((g > 150) & (g-r > 60) & (b-r > 30))
  if red is None or green is None:
    return None
  return red, green


def pairs(points):
  return [(a, b) for a, b in itertools.combinations(points, 2)
          if 60 <= b[0]-a[0] <= 155 and abs(a[1]-b[1]) <= 5]


def match(old, new, lo, hi):
  offsets = [b[0]-a[0] for a, b in zip(old, new, strict=True)]
  return (all(lo <= dx <= hi for dx in offsets) and abs(offsets[0]-offsets[1]) <= 4 and
          all(abs(a[1]-b[1]) <= 5 for a, b in zip(old, new, strict=True)))


class PairedLampTracker:
  """Measure paired left-red to right-green transitions on a stationary narrow camera."""

  def __init__(self):
    self.last = self.anchor = self.first_red = self.last_red = self.first_green = self.target = None

  def update(self, t, detections, stationary):
    if (not stationary or detections is None or not np.isfinite(t) or
        (self.last is not None and not 0 < t-self.last < .085)):
      self.__init__()
      return 'unknown'
    self.last = t
    reds, greens = detections
    red = pairs(reds)
    if self.anchor is None:
      if len(red) == 1:
        self.anchor, self.first_red, self.last_red = red[0], t, t
      return 'unknown'
    if len(red) == 1 and match(self.anchor, red[0], -4, 4):
      self.last_red = t
      if self.first_green is not None:
        self.first_red = t
      self.first_green = self.target = None
      return 'red' if t-self.first_red >= .75 else 'unknown'
    conflict = any(abs(x-u) < 12 and abs(y-v) < 10 for x, y in reds for u, v in self.anchor)
    matches = [pair for pair in pairs(greens) if match(self.anchor, pair, 14, 42)]
    if (self.last_red-self.first_red < .75 or conflict or red or len(matches) != 1 or
        (self.target is not None and not match(self.target, matches[0], -4, 4)) or
        (self.target is None and t-self.last_red > .3)):
      self.__init__()
      return 'unknown'
    if self.target is None:
      self.target, self.first_green = matches[0], t
    return 'green' if t-self.first_green >= .19 else 'unknown'


def replay(folder, start, end):
  """Yield video timestamps and associated model outputs, never substituting a nearby frame."""
  import av
  import zstandard
  from bisect import bisect_right
  from openpilot.cereal import log

  with (folder / 'rlog.zst').open('rb') as src, zstandard.ZstdDecompressor().stream_reader(src) as stream:
    raw = stream.read()
  indices, models, plans, cars = {}, {}, {}, []
  for e in log.Event.read_multiple_bytes(raw):
    k = e.which()
    if k == 'narrowRoadEncodeIdx':
      index = e.narrowRoadEncodeIdx
      indices[index.segmentId] = (index.frameId, index.timestampSof, index.timestampEof)
    elif k == 'carState':
      cars.append((e.logMonoTime, e.valid and e.carState.standstill))
    elif k == 'modelV2' and e.valid:
      m = e.modelV2
      if len(m.position.x):
        models[m.frameId] = (e.logMonoTime, m.timestampEof, m.position.x[-1], m.action.desiredAcceleration, m.action.shouldStop)
    elif k == 'longitudinalPlan' and e.valid:
      p = e.longitudinalPlan
      plans[p.modelMonoTime] = (p.trafficState, p.shouldStop)
  cars.sort()
  origin = indices[0][1]
  tracker = PairedLampTracker()
  with av.open(str(folder / 'fcamera.hevc')) as video:
    video.streams.video[0].thread_type = 'AUTO'
    for i, frame in enumerate(video.decode(video=0)):
      fid, stamp, eof = indices[i]
      t = (stamp-origin)*1e-9
      if t < start:
        continue
      if t > end:
        break
      j = bisect_right(cars, (stamp, True))-1
      stopped = j >= 0 and cars[j][1] and stamp-cars[j][0] < 100_000_000
      state = tracker.update(t, candidates(frame.to_ndarray(format='rgb24')), stopped)
      model = models.get(fid)
      if model is None or model[1] != eof or model[0] not in plans:
        yield t, fid, state, None, None, None, None
        continue
      mono, _, distance, accel, stop = model
      traffic, plan_stop = plans[mono]
      yield t, fid, state, (mono-origin)*1e-9, distance, accel, traffic == 2 and not (stop or plan_stop)


if __name__ == '__main__':
  import argparse
  import csv
  import sys
  from pathlib import Path

  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('folder', type=Path)
  parser.add_argument('--start', type=float, default=0.)
  parser.add_argument('--end', type=float, default=60.)
  args = parser.parse_args()
  writer = csv.writer(sys.stdout, lineterminator='\n')
  writer.writerow(['camera_s', 'frame_id', 'paired_lamps', 'model_s', 'path_m', 'action_mps2', 'policy_green_stop_released'])
  writer.writerows(replay(args.folder, args.start, args.end))
