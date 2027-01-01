"""Read-only C4 driving UI preview. No control publishers or video storage."""
import hashlib
import io
import ipaddress
import json
import logging
import struct
import math
import os
from pathlib import Path
import secrets
import threading
import time
from collections import deque

PAIR = Path("/dev/shm/kyd-monitor-pair")
PAIRED = Path("/data/.kyd-drive-monitor")
PERIOD = 0.1
RTC_PERIOD = 1 / 20
MAX_AGE = 0.25
# Model coordinates start at the camera, but the front bumper is what stops at the line.
# Estimate (m) for a mount at the top of the IONIQ 5 PE windshield, rounded up: too small draws the line too near.
CAMERA_TO_BUMPER = 2.2


_HOTSPOT = ipaddress.IPv4Network("192.168.43.0/24")
_PRIVATE = tuple(ipaddress.IPv4Network(net) for net in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16"))


def direct_view(request):
  # Use the TCP endpoints, never forwarded addresses. Reject cross-site requests
  # and hostnames (including DNS rebinding to a private C4 address).
  if request.headers.get("X-Monitor-View") != "1" or request.headers.get("Sec-Fetch-Site", "same-origin") != "same-origin":
    return False
  try:
    local, port = request.environ["werkzeug.socket"].getsockname()[:2]
    if request.host != f"{local}:{port}":
      return False
    peer = ipaddress.IPv4Address(request.remote_addr)
    address = ipaddress.IPv4Address(local)
    if peer == address or not any(peer in net and address in net for net in _PRIVATE):
      return False
    # C4 hotspot, or the phone acting as the gateway of C4's Wi-Fi link.
    # Never grant access to all other clients of a shared Wi-Fi network.
    routes = Path("/proc/net/route").read_text().splitlines()[1:]
    for row in routes:
      fields = row.split()
      if len(fields) < 8 or fields[0] != "wlan0" or not int(fields[3], 16) & 1:
        continue
      if fields[1] == "00000000" and int(fields[3], 16) & 2:
        if ipaddress.IPv4Address(bytes.fromhex(fields[2])[::-1]) == peer:
          return True
      elif local == "192.168.43.1" and peer in _HOTSPOT and fields[1] == "002BA8C0" and fields[7] == "00FFFFFF":
        return True
  except (AttributeError, KeyError, OSError, ValueError, TypeError):
    pass
  return False


def previously_paired(token):
  # Existing tablets can still use their local registration on another network.
  if not token or not token.isascii() or len(token) > 64:
    return False
  try:
    return secrets.compare_digest(hashlib.sha256(token.encode()).hexdigest(), PAIRED.read_text())
  except (OSError, ValueError, TypeError):
    return False


class Braking:
  def __init__(self):
    self.samples = deque(maxlen=5)

  def update(self, stamp, v, a, eligible):
    if not eligible or not (0.8 < v < 45 and -8 < a < -0.35):
      self.samples.clear()
      return None
    if self.samples and not 0 < stamp - self.samples[-1][0] <= .22:
      self.samples.clear()
    self.samples.append((stamp, a))
    if len(self.samples) < 3 or stamp - self.samples[0][0] < .16:
      return None
    values = sorted(x[1] for x in self.samples)
    if values[-1] - values[0] > .65:
      return None
    # Conditional estimate, not a physical stop line or a forecast of future brake commands.
    distance = v * v / (-2 * values[len(values) // 2])
    return round(distance, 1) if 0 < distance <= 120 else None


def project(sm, distance, width, height, transform, camera_width):
  import numpy as np
  cal = sm['extrinsicsCalibration']
  if transform is None or str(cal.calStatus) != 'calibrated':
    return None
  if len(cal.rpyCalib) != 3 or not cal.height or not .5 < cal.height[0] < 3:
    return None
  model = sm['modelV2'].position
  if not (len(model.x) == len(model.y) == len(model.z) >= 3):
    return None
  path = np.array([list(model.x), list(model.y), list(model.z)])
  if not np.isfinite(path).all():
    return None
  x, y, z = path
  end = int(np.argmax(x)) + 1
  if not (x[0] < distance <= x[end - 1]) or np.any(np.diff(x[:end]) <= 0):
    return None
  right = np.interp(distance, x[:end], y[:end])
  down = np.interp(distance, x[:end], z[:end]) + cal.height[0]
  points = np.array([[distance, distance], [right - 1., right + 1.], [down, down]])
  uv = transform @ points
  if not np.isfinite(uv).all() or min(uv[2]) <= 0:
    return None
  xy = (uv[:2] / uv[2]).T / [width, height]
  return xy.tolist() if np.all((xy >= 0) & (xy <= [camera_width / width, 1])) else None


def telemetry(sm, stamp, braking, width, height, transform, camera_width):
  def fresh(name, window=.15):
    return sm.valid[name] and abs(sm.logMonoTime[name] * 1e-9 - stamp) <= window

  cs, plan = sm['carState'], sm['longitudinalPlan']
  result = {'state': 'waiting'}
  if not fresh('carState') or not cs.canValid or not math.isfinite(cs.vEgo) or not math.isfinite(cs.aEgo):
    braking.samples.clear()
    return result
  v, a = cs.vEgo, cs.aEgo
  result.update(speed=round(v * 3.6), accel=round(a, 2))
  if not all(fresh(k) for k in ('longitudinalPlan', 'modelV2', 'radarState', 'carControl')):
    braking.samples.clear()
    return result
  radar = sm['radarState']
  lead = plan.hasLead or radar.leadOne.present or radar.leadTwo.present
  active = sm['carControl'].longActive and not cs.gasPressed and not cs.brakePressed and not plan.fcw
  # TrafficState.red and XState.e2eStop/e2eStopped are serialized as integers.
  red = plan.trafficState == 1 and plan.xState in (3, 5)
  signal = sm['kisaNavigation'].signalDisplay
  if fresh('kisaNavigation', .3) and signal.source in ('TMAP', 'VISION'):
    red = signal.operatingMode == 'NORMAL' and signal.movement in ('straight', 'observed') and signal.straightState == 1
  stopping = active and red and not lead and (plan.xState in (3, 5) or plan.shouldStop)
  result['state'] = 'stopped' if cs.standstill else 'braking' if stopping else 'driving'
  result['e2e'] = bool(plan.e2eLongActive)
  distance = braking.update(stamp, v, a, stopping and not cs.standstill and not (cs.leftBlinker or cs.rightBlinker)
                            and abs(cs.steeringAngleDeg) <= 20)
  if distance is not None:
    result['distance'] = distance
    if abs(plan.modelMonoTime * 1e-9 - stamp) <= .15 and fresh('extrinsicsCalibration', 1.):
      result['line'] = project(sm, distance + CAMERA_TO_BUMPER, width, height, transform, camera_width)
  return result


# A single outstanding request in RAM. The UI never waits on the reader or encodes images.
SLOT = Path('/dev/shm/kyd-road-screen')
HEADER = struct.Struct('<dI')
SIZE = (536, 240)


class ScreenCapture:
  def __init__(self):
    self.due = 0.
    self.braking = Braking()
    self.telemetry_retry = 0.
    self.active_until = 0.
    self.rtc_due = self.last_stamp = 0.

  def capture(self, view, rect, sm, screen, alert):
    now = time.monotonic()
    if now < self.due or rect.x or rect.y or (rect.width, rect.height) != SIZE:
      return
    self.due = now + .04
    try:
      import fcntl
      with open(os.open(SLOT, os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK), 'r+b', buffering=0) as f:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        request = f.read(HEADER.size)
        if len(request) != HEADER.size:
          return
        started, length = HEADER.unpack(request)
        # Negative request time selects native WebRTC capture. A completed slot
        # always carries the positive camera timestamp, as in the HTTP protocol.
        rtc = started < 0
        if length or not 0 <= now - abs(started) < .22 or view.frame is None or view.client is None:
          return
        self.active_until = now + .5
        stamp = view.client.timestamp_eof * 1e-9
        if not 0 <= now - stamp < MAX_AGE:
          if rtc:
            self.due = now
          return
        if rtc and (stamp <= self.last_stamp or now < self.rtc_due):
          self.due = now
          return
        rgba = screen()
        w, h = SIZE
        if rgba.shape != (h, w, 4) or rgba.itemsize != 1:
          return
        info = {'state': 'waiting'}
        if now >= self.telemetry_retry:
          try:
            transform = view._model_renderer._car_space_transform
            info = telemetry(sm, stamp, self.braking, w, h, transform, view._content_rect.width)
            if alert:
              info.pop('line', None)
          except Exception:
            self.braking.samples.clear()
            self.telemetry_retry = now + 5.
            logging.exception('Monitor telemetry unavailable')
        meta = json.dumps(info, allow_nan=False).encode()
        if f.write(meta) == len(meta) and f.write(memoryview(rgba).cast('B')) == w*h*4:
          os.pwrite(f.fileno(), HEADER.pack(stamp, len(meta)), 0)
          self.last_stamp = stamp
          if rtc:
            # Anchor deadlines to prevent display refresh jitter from accumulating.
            self.rtc_due = max(self.rtc_due + RTC_PERIOD, now + RTC_PERIOD - .008)
            self.due = self.rtc_due
          else:
            self.due = now + PERIOD - .012
    except (FileNotFoundError, BlockingIOError):
      # A viewer can reconnect between captures. Only poll slowly when idle.
      self.due = now if now < self.active_until else now + .09
    except Exception:
      self.due = now + 2.
      logging.exception('Skipping monitor capture')


def encode(raw, compact=False):
  # Raylib CPU rows are bottom-up. Preserve the native HUD resolution.
  try:
    from PIL import Image
  except ImportError:
    # Devices without Pillow use two bytes per pixel instead of uncompressed RGBA.
    import numpy as np
    pixels = np.frombuffer(raw, dtype='<u4')
    if compact:
      pixels = pixels.reshape(SIZE[1], SIZE[0])[::2, ::2]
    rgb = ((pixels & 0xf8) << 8) | ((pixels >> 5) & 0x7e0) | ((pixels >> 19) & 31)
    return 'rgb565', rgb.astype('<u2').tobytes()
  out = io.BytesIO()
  Image.frombytes('RGB', SIZE, raw, 'raw', 'RGBX', 0, -1).save(out, 'JPEG', quality=66 if compact else 86, subsampling=2 if compact else 0)
  return 'jpeg', out.getvalue()


class Preview:
  def __init__(self):
    self.lock = threading.Lock()

  def get(self, after, compact=False, *, screen=None):
    import fcntl
    if not self.lock.acquire(False):
      return None
    try:
      start = time.monotonic()
      with open(os.open(SLOT, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600), 'r+b', buffering=0) as f:
        try:
          f.truncate(0)
          f.write(HEADER.pack(start if screen is None else -start, 0))
          while time.monotonic() - start < .23:
            time.sleep(.006)
            stamp, length = HEADER.unpack(os.pread(f.fileno(), HEADER.size, 0))
            if not length:
              continue
            fcntl.flock(f, fcntl.LOCK_SH)
            if not after < stamp or length > 4096:
              return None
            info = json.loads(f.read(length))
            w, h = SIZE
            if screen is not None:
              if f.readinto(screen) != w*h*4 or time.monotonic() - stamp >= MAX_AGE:
                return None
              return stamp, info
            raw = f.read(w*h*4)
            if len(raw) != w*h*4:
              return None
            kind, body = encode(raw, compact)
            if compact and kind == 'rgb565':
              w, h = w//2, h//2
            info.update(kind=kind, w=w, h=h, stamp=stamp)
            return stamp, info, body
        finally:
          SLOT.unlink(missing_ok=True)
    except (OSError, ValueError, struct.error):
      logging.exception('Road preview unavailable')
    finally:
      self.lock.release()
    return None


def register(app):
  from flask import Response, request, send_file
  preview = Preview()

  @app.get('/monitor/')
  def monitor():
    response = send_file(str(Path(__file__).resolve().with_name('drive_monitor.html')), conditional=False)
    response.headers['Cache-Control'] = 'no-store'
    response.headers['Content-Security-Policy'] = ("default-src 'none'; connect-src 'self'; script-src 'unsafe-inline'; "
                                                  "style-src 'unsafe-inline'; frame-ancestors 'none'; base-uri 'none'")
    return response

  def packet(after, start, compact):
    item = preview.get(after, compact)
    if not item:
      return None
    stamp, info, data = item
    now = time.monotonic()
    age = now - stamp
    if not 0 <= age < MAX_AGE:
      return None
    # Cumulative server time keeps network backlog visible to the client.
    meta = json.dumps(dict(info, age=math.ceil(age*1000), wait=math.floor((now-start)*1000)), allow_nan=False)
    return stamp, meta, data

  @app.post('/monitor/rtc')
  def negotiate():
    if not direct_view(request) and not previously_paired(request.headers.get('X-Monitor-Token', '')):
      return '', 403
    if not request.is_json or not 0 < (request.content_length or 0) <= 65536:
      return '', 400
    from openpilot.selfdrive.kisapilot.monitor_rtc import answer
    return answer(request.get_json(), request.environ["werkzeug.socket"].getsockname()[0], request.remote_addr, preview)

  @app.get('/monitor/frame')
  @app.get('/monitor/stream')
  def frame():
    if not direct_view(request) and not previously_paired(request.headers.get('X-Monitor-Token', '')):
      return '', 403
    start = time.monotonic()
    compact = request.args.get('compact') == '1'
    first = packet(request.args.get('after', 0., type=float), start, compact)
    if not first:
      return '', 204
    if request.path == '/monitor/frame':
      return Response(first[2], mimetype='application/octet-stream',
                      headers={'Cache-Control': 'no-store', 'X-Monitor-Meta': first[1]})

    def stream():
      # Pull only one picture per write. Renew periodically to recheck access.
      current = first
      while current:
        stamp, meta, data = current
        header = meta.encode('ascii')
        yield struct.pack('!HI', len(header), len(data)) + header + data
        if time.monotonic() - start >= 10.:
          break
        current = packet(stamp, start, compact)

    return Response(stream(), mimetype='application/octet-stream',
                    headers={'Cache-Control': 'no-store, no-transform', 'X-Accel-Buffering': 'no',
                             'X-Content-Type-Options': 'nosniff'})
