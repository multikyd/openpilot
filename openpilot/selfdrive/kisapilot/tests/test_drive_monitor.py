import asyncio
import json
import tempfile
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

from openpilot.selfdrive.kisapilot import drive_monitor as dm


class Messages(dict):
  def sync(self, stamp):
    self.logMonoTime = dict.fromkeys(self, int(stamp*1e9))
    self.valid = dict.fromkeys(self, True)
    self['longitudinalPlan'].modelMonoTime = self.logMonoTime['modelV2']


class MonitorTests(unittest.TestCase):
  def setUp(self):
    root = tempfile.TemporaryDirectory()
    self.addCleanup(root.cleanup)
    self.enterContext(patch.object(dm, 'PAIRED', Path(root.name)/'registered'))
    self.sm = Messages(carState=NS(vEgo=10., aEgo=-2., canValid=True, gasPressed=False, brakePressed=False,
                                   leftBlinker=False, rightBlinker=False, standstill=False, steeringAngleDeg=0.),
                       carControl=NS(longActive=True), radarState=NS(leadOne=NS(present=False), leadTwo=NS(present=False)),
                       longitudinalPlan=NS(hasLead=False, trafficState=1, xState=3, fcw=False, shouldStop=False, e2eLongActive=True),
                       modelV2=NS(position=NS(x=[0., 10., 30.], y=[0.]*3, z=[0.]*3)),
                       kisaNavigation=NS(signalDisplay=NS(source='TMAP', movement='straight', operatingMode='NORMAL', straightState=1)),
                       deviceState=NS(deviceType='mici'), narrowRoadCameraState=NS(sensor='os04c10'),
                       extrinsicsCalibration=NS(calStatus='calibrated', height=[1.2], rpyCalib=[0.]*3))
    self.enterContext(patch.object(dm, 'SLOT', Path(root.name)/'screen'))
    self.transform = np.array([[268., 300., 0.], [120., 0., 300.], [1., 0., 0.]])
    self.braking = dm.Braking()

  def sample(self, t):
    self.sm.sync(t)
    return dm.telemetry(self.sm, t, self.braking, 536, 240, self.transform, 450)

  def test_line(self):
    self.assertNotIn('distance', self.sample(1.))
    self.assertNotIn('distance', self.sample(1.1))
    out = self.sample(1.2)
    self.assertEqual(out['distance'], 25.)
    left, right = out['line']
    self.assertLess(left[0], .5)
    self.assertGreater(right[0], .5)
    self.assertGreater(left[1], .5)
    self.sm['extrinsicsCalibration'].calStatus = 'uncalibrated'
    self.assertIsNone(self.sample(1.3)['line'])
    self.sm['carState'].aEgo = -.5
    self.assertNotIn('distance', self.sample(1.4))

  def test_line_is_at_bumper(self):
    for t in (1., 1.1, 1.2):
      out = self.sample(t)
    x = out['distance'] + dm.CAMERA_TO_BUMPER
    self.assertAlmostEqual(out['line'][0][1], (120*x + 300*1.2) / x / 240)

  def test_suppression(self):
    for obj, key, value in [(self.sm['radarState'].leadTwo, 'present', True),
                            (self.sm['kisaNavigation'].signalDisplay, 'straightState', 2),
                            (self.sm['carControl'], 'longActive', False), (self.sm['carState'], 'brakePressed', True)]:
      with patch.object(obj, key, value):
        for i in range(5):
          self.assertNotIn('distance', self.sample(1+i*.1))
    self.sm.sync(3.)
    self.assertNotIn('speed', dm.telemetry(self.sm, 3.4, self.braking, 536, 240, self.transform, 450))

  def test_existing_tablet(self):
    self.assertFalse(dm.previously_paired(''))
    dm.PAIRED.write_text(dm.hashlib.sha256(b'old').hexdigest())
    self.assertTrue(dm.previously_paired('old'))
    self.assertFalse(dm.previously_paired('other'))

  def test_direct_hotspots(self):
    from flask import Flask
    app = Flask(__name__)
    dm.register(app)
    client = app.test_client()
    page = client.get('/monitor/')
    self.assertNotIn(b'<form', page.data)
    page.close()
    self.assertEqual(client.post('/monitor/pair').status_code, 404)

    def get(local, peer, host=None, **headers):
      env = {'werkzeug.socket': NS(getsockname=lambda: (local, 5005)), 'REMOTE_ADDR': peer}
      return client.get('/monitor/frame', base_url=f'http://{host or local}:5005', environ_overrides=env,
                        headers={'X-Monitor-View':'1', **headers}).status_code

    routes = ('Iface Destination Gateway Flags RefCnt Use Metric Mask\n'
              'wlan0 002BA8C0 00000000 0001 0 0 0 00FFFFFF\n'
              'wlan0 00000000 0101A8C0 0003 0 0 0 00000000\n')
    with patch.object(dm.Preview, 'get', return_value=(time.monotonic(), {}, b'frame')) as read, \
         patch.object(Path, 'read_text', return_value=routes):
      self.assertEqual(get('192.168.43.1','192.168.43.20'), 200)
      self.assertEqual(get('192.168.1.50','192.168.1.1'), 200)
      self.assertEqual(get('192.168.1.50','192.168.1.51'), 403)
      self.assertEqual(get('192.168.43.1','192.168.43.20',host='example.org'), 403)
      self.assertEqual(get('192.168.43.1','192.168.43.20',**{'Sec-Fetch-Site':'cross-site'}), 403)
      self.assertEqual(get('192.168.43.1','203.0.113.1',**{'X-Forwarded-For':'192.168.43.20'}), 403)
      self.assertEqual(read.call_count, 2)

  def test_viewport(self):
    self.sample(1.)
    self.sample(1.1)
    self.transform[0, 0] = 450.
    self.assertIsNone(self.sample(1.2)['line'])

  def test_ui_frame(self):
    capture = dm.ScreenCapture()
    view = NS(client=NS(timestamp_eof=0), frame=True, _model_renderer=NS(_car_space_transform=self.transform),
              _content_rect=NS(width=450))
    rect = NS(width=536, height=240, x=0, y=0)
    pixels = np.zeros((240, 536, 4), dtype=np.uint8)
    pixels[-24:, :, 0] = 255
    pixels[:, :, 3] = 255
    capture.capture(view, rect, self.sm, lambda: self.fail('idle screen read'), False)
    with ThreadPoolExecutor(1) as pool:
      reply = pool.submit(dm.Preview().get, 0.)
      deadline = time.monotonic() + .18
      while not reply.done() and time.monotonic() < deadline:
        now = time.monotonic()
        self.sm.sync(now)
        view.client.timestamp_eof = int(now*1e9)
        capture.capture(view, rect, self.sm, lambda: pixels, False)
        time.sleep(.005)
      stamp, info, data = reply.result()
    self.assertFalse(dm.SLOT.exists())
    self.assertEqual((info['w'], info['h']), dm.SIZE)
    self.assertEqual(info['speed'], 36)
    if info['kind'] == 'jpeg':
      from PIL import Image
      image = Image.open(dm.io.BytesIO(data))
      self.assertGreater(image.getpixel((20, 10))[0], 240)
      self.assertLess(image.getpixel((20, 200))[0], 10)
    else:
      self.assertEqual(len(data), 536*240*2)

  def test_rgb565(self):
    with patch.dict('sys.modules', {'PIL': None}):
      self.assertEqual(dm.encode(bytes.fromhex('ff0000ff 00ff00ff 0000ffff')), ('rgb565', bytes.fromhex('00f8 e007 1f00')))

  def test_read_only_stream(self):
    from flask import Flask
    app = Flask(__name__)
    dm.register(app)
    c = app.test_client()
    self.assertEqual(c.get('/monitor/frame').status_code, 403)
    self.assertEqual(c.post('/monitor/frame').status_code, 405)
    token = 'already-paired'
    dm.PAIRED.write_text(dm.hashlib.sha256(token.encode()).hexdigest())
    headers = {'X-Monitor-Token':token}
    with patch.object(dm.Preview, 'get', return_value=(time.monotonic()-1, {}, b'old')):
      self.assertEqual(c.get('/monitor/frame', headers=headers).status_code, 204)
    with patch.object(dm.Preview, 'get', return_value=(time.monotonic(), {'speed':36}, b'now')):
      reply = c.get('/monitor/frame', headers=headers)
      self.assertEqual(reply.data, b'now')
      self.assertIn('wait', reply.headers['X-Monitor-Meta'])


  def test_stream_framing_and_access(self):
    import json
    import struct
    from flask import Flask
    app = Flask(__name__)
    dm.register(app)
    c = app.test_client()
    token = 'monitor-test'
    dm.PAIRED.write_text(dm.hashlib.sha256(token.encode()).hexdigest())
    headers = {'X-Monitor-Token': token}
    url = '/monitor/stream?compact=1'
    self.assertEqual(c.get(url).status_code, 403)
    self.assertEqual(c.post(url, headers=headers).status_code, 405)
    now = time.monotonic()
    pictures = [(now-.10, {'stamp': now-.10}, b'one'), (now-.05, {'stamp': now-.05}, b'two'), None]
    with patch.object(dm.Preview, 'get', side_effect=pictures) as get:
      reply = c.get(url, headers=headers, buffered=True)
      self.assertEqual(reply.status_code, 200)
      chunks = list(reply.response)
      self.assertEqual(len(chunks), 2)
      for chunk, (stamp, _, body) in zip(chunks, pictures[:2], strict=True):
        m, n = struct.unpack('!HI', chunk[:6])
        self.assertEqual(json.loads(chunk[6:6+m])['stamp'], stamp)
        self.assertEqual((chunk[6+m:], n), (body, len(body)))
      self.assertEqual([call.args for call in get.call_args_list], [(0., True), (now-.10, True), (now-.05, True)])

  def test_compact_fallback(self):
    raw = bytes(dm.SIZE[0]*dm.SIZE[1]*4)
    with patch.dict('sys.modules', {'PIL': None}):
      kind, body = dm.encode(raw, compact=True)
      self.assertEqual(kind, 'rgb565')
      self.assertEqual(len(body), dm.SIZE[0]*dm.SIZE[1]//2)

  def test_rtc_signaling(self):
    from flask import Flask
    from openpilot.selfdrive.kisapilot import monitor_rtc as rtc
    app = Flask(__name__)
    dm.register(app)
    client = app.test_client()
    env = {'werkzeug.socket': NS(getsockname=lambda: ('192.168.43.1', 5005)), 'REMOTE_ADDR': '192.168.43.2'}
    url = '/monitor/rtc'
    sdp = 'm=video 9 RTP/SAVPF 100\r\na=recvonly\r\nm=application 9 UDP/DTLS/SCTP webrtc-datachannel\r\n'
    self.assertEqual(client.post(url, json={'sdp': sdp}).status_code, 403)
    self.assertEqual(client.get(url).status_code, 405)
    with patch.object(dm, 'direct_view', return_value=True), patch.object(rtc.os, 'access', return_value=False):
      for offer in ['', 'm=audio 9 RTP/SAVPF 100\r\n'+sdp, sdp.replace('recvonly', 'sendonly')]:
        self.assertEqual(client.post(url, json={'sdp': offer}, environ_overrides=env).status_code, 400)
      self.assertEqual(client.post(url, json={'sdp': sdp}, environ_overrides=env).status_code, 503)

  def test_rtc_waits_for_ui_and_pairs_packet(self):
    from openpilot.selfdrive.kisapilot.monitor_rtc import ScreenTrack
    async def receive():
      sent = []
      replies = iter([None, (10.05, {'speed': 42})])
      track = ScreenTrack(NS(get=lambda *a, **kw: next(replies)), 10.)
      track.offset = 0xfffffff0
      channel = NS(is_open=lambda: True, send=sent.append)
      track.stream = NS(get_messaging_channel=lambda: channel, get_receiver_report_stats=lambda: {})
      async def start():
        self.assertEqual(sent, ['waiting'])
        data = asyncio.StreamReader()
        data.feed_data(b'\x03\0\0\0abc')
        track.process = NS(stdin=NS(write=lambda command: None), stdout=data)
      track.open = start
      try:
        packet = await track.recv()
        self.assertEqual((packet.pts, bytes(packet)), (4500, b'abc'))
        meta = json.loads(sent[-1])
        self.assertEqual((meta['rtp'], meta['speed']), (4484, 42))
      finally:
        track.process = None
        await track.close()
    asyncio.run(receive())

  def test_rtc_bitrate_and_keyframe(self):
    from openpilot.selfdrive.kisapilot.monitor_rtc import ScreenTrack
    track = ScreenTrack(None, 0.)
    report = NS(fraction_lost=0, highest_seq_no=100)
    track.stream = NS(get_receiver_report_stats=lambda: {'road': report})
    self.assertEqual(track.command(), bytes([0]))
    report.fraction_lost, report.highest_seq_no = 10, 101
    track.request_keyframe()
    self.assertEqual(track.command(), bytes([3]))
    self.assertEqual(track.command(), bytes([2]))
    track.low_until = 0.
    self.assertEqual(track.command(), bytes([0]))

  def test_rtc_capture_at_20_hz_without_jpeg(self):
    capture = dm.ScreenCapture()
    view = NS(client=NS(timestamp_eof=0), frame=True, _model_renderer=NS(_car_space_transform=self.transform),
              _content_rect=NS(width=450))
    rect = NS(width=536, height=240, x=0, y=0)
    pixels = np.zeros((240, 536, 4), dtype=np.uint8)
    samples = []
    for tick in range(60):
      now = 100. + tick/60.
      view.client.timestamp_eof = int((now-.015)*1e9)
      self.sm.sync(now)
      dm.SLOT.write_bytes(dm.HEADER.pack(-now, 0))
      with patch.object(dm.time, 'monotonic', return_value=now):
        capture.capture(view, rect, self.sm, lambda: samples.append(tick) or pixels, False)
    self.assertEqual(samples, list(range(0, 60, 3)))

  def test_rtc_reads_raw_slot(self):
    capture = dm.ScreenCapture()
    view = NS(client=NS(timestamp_eof=0), frame=True, _model_renderer=NS(_car_space_transform=self.transform),
              _content_rect=NS(width=450))
    rect = NS(width=536, height=240, x=0, y=0)
    pixels = np.full((240, 536, 4), 71, dtype=np.uint8)
    raw = bytearray(pixels.nbytes)
    with ThreadPoolExecutor(1) as pool, patch.object(dm, 'encode', side_effect=AssertionError):
      reply = pool.submit(dm.Preview().get, 0., screen=raw)
      while not reply.done():
        now = time.monotonic()
        self.sm.sync(now)
        view.client.timestamp_eof = int(now*1e9)
        capture.capture(view, rect, self.sm, lambda: pixels, False)
        time.sleep(.005)
      stamp, info = reply.result()
    self.assertGreater(stamp, 0.)
    self.assertEqual(info['speed'], 36)
    self.assertEqual(raw, pixels.tobytes())
    self.assertFalse(dm.SLOT.exists())
