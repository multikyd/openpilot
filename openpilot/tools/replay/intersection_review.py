"""Offline intersection review only. Detections cannot establish right of way or clearance.

Run python -m openpilot.tools.replay.intersection_review SEGMENT MODEL --start S --end E
with PyAV, OpenCV and OpenCV Zoo object_detection_yolox_2022nov.onnx.
"""
import numpy as np


class RoadUsers:
  def __init__(self, path):
    import cv2
    self.net = cv2.dnn.readNet(str(path))
    grids = []
    for stride in (8, 16, 32):
      n = 640 // stride
      y, x = np.indices((n, n))
      grids.append(np.stack([x, y, np.full_like(x, stride)], axis=-1).reshape(-1, 3))
    self.grid = np.concatenate(grids)

  def detect(self, rgb, wide=False):
    import cv2
    if rgb.shape != (760, 1344, 3):
      raise ValueError('Expected 1344x760 RGB camera frames')
    # Crop sky and dashboard to retain more detail at the crosswalk.
    if wide:
      corrected = np.sqrt(rgb.astype(np.float32)*255).astype(np.uint8)
      return self.tile(corrected, 0, 140, 700, 600) + self.tile(corrected, 644, 140, 700, 600)
    return self.tile(rgb, 0, 270, 1344, 650)

  def tile(self, rgb, left, top, width, bottom):
    import cv2
    crop = rgb[top:bottom, left:left+width]
    h = round(len(crop)*640/width)
    image = np.full((640, 640, 3), 114, np.uint8)
    image[:h] = cv2.resize(crop, (640, h))
    self.net.setInput(cv2.dnn.blobFromImage(image))
    raw = self.net.forward()[0]
    if raw.shape != (8400, 85) or not np.isfinite(raw).all():
      raise ValueError('Invalid YOLOX output')
    labels = raw[:, 5:].argmax(axis=1)
    scores = raw[:, 4]*raw[np.arange(len(raw)), labels+5]
    take = (scores >= .3) & np.isin(labels, [0, 1, 2, 3, 5, 7])
    grid = self.grid[take]
    xy = (raw[take, :2]+grid[:, :2])*grid[:, 2:]
    wh = np.exp(raw[take, 2:4])*grid[:, 2:]
    boxes = np.column_stack((xy-wh/2, wh))*width/640
    boxes[:, :2] += (left, top)
    objects = []
    for i in cv2.dnn.NMSBoxesBatched(boxes.tolist(), scores[take].tolist(), labels[take].tolist(), .29, .5):
      label = int(labels[take][i])
      kind = 'person' if label == 0 else 'rider' if label in (1, 3) else 'vehicle'
      objects.append((kind, round(float(scores[take][i]), 3), *map(round, boxes[i])))
    return objects


def lateral_candidates(previous, current):
  """Screen-space motion only. Moving diagonally or turning can also trigger this."""
  for kind, _, x, y, w, h in current:
    if kind != 'vehicle':
      continue
    matches = []
    for old_kind, _, u, v, a, b in previous:
      if old_kind != kind or min(a, b, w, h) < 10 or not (.75 < a/w < 1.33 and .75 < b/h < 1.33):
        continue
      dx, dy = x-u+(w-a)/2, y-v+(h-b)/2
      if abs(dy) <= h*.2 and abs(dx) < w:
        matches.append(dx)
    if len(matches) == 1 and abs(matches[0]) >= max(6, .12*w):
      yield (x, y, round(matches[0]))


def symbol(mask):
  """Classify only resolved silhouettes. A round candidate has no lane assignment."""
  y, x = np.nonzero(mask)
  if not len(x):
    return 'unknown'
  shape = mask[y.min():y.max()+1, x.min():x.max()+1]
  h, w = shape.shape
  if min(h, w) < 12:
    return 'unresolved'
  fill = shape.mean()
  if .85 <= w/h <= 1.18 and .68 <= fill <= .86 and shape[h//2, w//2]:
    return 'round_candidate'
  if 1.25 <= w/h <= 2.5 and .22 < fill < .65 and shape[h//2].mean() > .85:
    col = shape.mean(axis=0)
    if col[w//3] > .68 and col[-w//4:].mean() < .35 and col[0] < .35:
      return 'left_arrow_candidate'
  return 'unknown'


def lamp_shapes(rgb, target):
  if target is None:
    return []
  result = []
  for x, y in target:
    x, y = round(x)+336, round(y)+112
    r, g, b = rgb[y-11:y+12, x-11:x+12].astype(np.int16).transpose(2, 0, 1)
    if np.count_nonzero((r > 240) & (g > 240) & (b > 240)) >= 5:
      result.append('overexposed')
    else:
      result.append(symbol((g > 150) & (g-r > 60) & (b-r > 30)))
  return result


def review(folder, model_path, start, end):
  import av
  import zstandard
  from bisect import bisect_right
  from openpilot.cereal import log
  from openpilot.tools.replay.paired_lamps import PairedLampTracker, candidates, pairs

  with (folder / 'rlog.zst').open('rb') as f, zstandard.ZstdDecompressor().stream_reader(f) as stream:
    raw = stream.read()
  times = {'narrowRoadEncodeIdx': {}, 'wideRoadEncodeIdx': {}}
  cars = []
  for e in log.Event.read_multiple_bytes(raw):
    key = e.which()
    if key in times:
      idx = getattr(e, key)
      times[key][idx.segmentId] = idx.timestampSof
    elif key == 'carState':
      cars.append((e.logMonoTime, e.valid and e.carState.standstill))
  cars.sort()
  net = RoadUsers(model_path)
  origin = times['narrowRoadEncodeIdx'][0]
  tracker = PairedLampTracker()
  for camera, key in [('fcamera', 'narrowRoadEncodeIdx'), ('ecamera', 'wideRoadEncodeIdx')]:
    previous = []
    last = None
    with av.open(str(folder / (camera+'.hevc'))) as video:
      video.streams.video[0].thread_type = 'AUTO'
      for i, frame in enumerate(video.decode(video=0)):
        stamp = times[key][i]
        t = (stamp-origin)*1e-9
        if t < start:
          continue
        if t > end:
          break
        j = bisect_right(cars, (stamp, True))-1
        stopped = j >= 0 and cars[j][1] and stamp-cars[j][0] < 100_000_000
        rgb = frame.to_ndarray(format='rgb24')
        record = dict(camera=camera, t=round(t, 4), stationary=stopped)
        if camera == 'fcamera':
          det = candidates(rgb)
          state = tracker.update(t, det, stopped)
          record.update(lamps=state, shapes=lamp_shapes(rgb, tracker.target), lane='unverified',
                        multiple_green_pairs=det is not None and len(pairs(det[1])) > 1)
        if i % 5 == 0:
          objects = net.detect(rgb, camera == 'ecamera')
          motion = list(lateral_candidates(previous, objects)) if stopped and last is not None and t-last < .32 else []
          record.update(objects=objects, lateral_candidates=motion)
          previous, last = (objects, t) if stopped else ([], None)
        yield record


if __name__ == '__main__':
  import argparse
  import json
  from pathlib import Path

  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('folder', type=Path)
  parser.add_argument('model', type=Path)
  parser.add_argument('--start', type=float, default=0.)
  parser.add_argument('--end', type=float, default=60.)
  args = parser.parse_args()
  for record in review(args.folder, args.model, args.start, args.end):
    print(json.dumps(record))
