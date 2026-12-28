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
    self.enterContext(patch.object(dm, 'PAIR', Path(root.name)/'pin'))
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

  def test_registration(self):
    auth = dm.Access()
    self.assertFalse(auth.check(''))
    code = dm.new_code()
    token = auth.check('', code)
    self.assertTrue(token)
    self.assertFalse(auth.check('', code))
    self.assertEqual(dm.Access().check(token), token)
    code = dm.new_code()
    self.assertFalse(auth.check(token))
    for _ in range(5):
      self.assertFalse(auth.check('', 'invalid'))
    self.assertFalse(auth.check('', code))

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
    token = c.post('/monitor/pair', headers={'X-Monitor-Code':dm.new_code()}).get_data(as_text=True)
    headers = {'X-Monitor-Token':token}
    with patch.object(dm.Preview, 'get', return_value=(time.monotonic()-1, {}, b'old')):
      self.assertEqual(c.get('/monitor/frame', headers=headers).status_code, 204)
    with patch.object(dm.Preview, 'get', return_value=(time.monotonic(), {'speed':36}, b'now')):
      reply = c.get('/monitor/frame', headers=headers)
      self.assertEqual(reply.data, b'now')
      self.assertIn('wait', reply.headers['X-Monitor-Meta'])
