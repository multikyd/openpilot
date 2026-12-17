import math
import unittest
from types import SimpleNamespace as NS

import numpy as np

from openpilot.selfdrive.kisapilot.nav_preview import RoutePreview
from openpilot.selfdrive.kisapilot.route_curve import RouteCeiling, route_target


class Feed(dict):
  pass


def approach(distance=120., radius=85., source="naver-map", speed=80., second=False):
  # GPS fixes every two metres, with an optional opposite bend after a short tangent.
  d = np.arange(0., 451., 2.)
  length = min(110., 1.45 * abs(radius))
  yaw = np.clip(d-distance, 0., length) / radius
  if second:
    yaw -= np.clip(d-distance-length-15., 0., 75.) / 55.
  angle = (yaw[1:] + yaw[:-1]) / 2
  x = np.r_[0., np.cumsum(2*np.cos(angle))]
  y = np.r_[0., np.cumsum(2*np.sin(angle))]
  points = np.column_stack((127+y/88754., 37+x/111133.))
  preview = RoutePreview(points)
  assert preview.project(127., 37., 0.)
  nav = NS(naviConnected=True, naviSource=source, xTurnInfo=-1, xDistToTurn=-1, routeCurveSpeed=0.)
  car = NS(vEgo=speed/3.6, canValid=True, gasPressed=False, brakePressed=False, vCluRatio=1.)
  model = NS(position=NS(x=x[:33], y=y[:33]))
  sm = Feed(kisaNavigation=nav, carState=car, carControl=NS(longActive=True), modelV2=model)
  sm.valid = {k: True for k in sm}
  sm.alive = sm.valid.copy()
  sm.recv_time = {k: 100. for k in sm}
  sm.logMonoTime = {'kisaNavigation': 100_000_000_000}
  return sm, preview


def target(sm, preview, mode=2, stamp=100., factor=1.):
  nav = sm['kisaNavigation']
  nav.routeCurveSpeed = route_target(sm, nav, preview, 100., stamp, mode, factor, 40., 1.2)
  return nav.routeCurveSpeed * 3.6


class TestRouteCurve(unittest.TestCase):
  def test_both_providers_and_directions(self):
    for source in ('naver-map', 'tmap'):
      for sign in (1, -1):
        speeds = [target(*approach(d, 85*sign, source)) for d in (240, 180, 120, 80, 40, 0)]
        self.assertGreater(speeds[0], 80.)
        self.assertLess(speeds[2], 80.)
        self.assertTrue(all(a >= b-.1 for a,b in zip(speeds, speeds[1:])))
        self.assertAlmostEqual(speeds[-1], 45.7, delta=.5)

  def test_saved_factor(self):
    self.assertAlmostEqual(target(*approach(0), factor=.9), 41.2, delta=.1)

  def test_radius_and_floor(self):
    caps = [target(*approach(0, r)) for r in (300, 150, 85, 55, 40, 30, 20)]
    self.assertTrue(all(a >= b for a,b in zip(caps, caps[1:])))
    self.assertEqual(caps[-1], 40.)

  def test_second_bend_is_visible(self):
    self.assertLess(target(*approach(15, 250, second=True)), target(*approach(15, 250)))

  def test_modes_and_stale_or_unmatched_data(self):
    sm, p = approach()
    self.assertGreater(target(sm, p, 3), 0.)
    for mode in (0, 1):
      self.assertEqual(target(sm, p, mode), 0.)
    self.assertEqual(target(sm, p, stamp=98.), 0.)
    self.assertEqual(target(*approach(500)), 0.)
    for key in ('carState','modelV2'):
      sm.valid[key] = False
      self.assertEqual(target(sm, p), 0.)
      sm.valid[key] = True
    sm['kisaNavigation'].xTurnInfo = 1
    sm['kisaNavigation'].xDistToTurn = 110
    self.assertEqual(target(sm, p), 0.)
    sm['kisaNavigation'].xTurnInfo = -1
    p.project(127.0002, 37., 0.)
    self.assertEqual(target(sm, p), 0.)
    p.project(127., 37., 0.)
    sm['modelV2'].position.y = np.linspace(0., 20., 33)
    self.assertEqual(target(sm, p), 0.)
    sm['modelV2'].position.y[1] = math.nan
    self.assertEqual(target(sm, p), 0.)

  def test_no_braking_for_single_corner(self):
    sm, p = approach()
    p.geometry = [(min(i, 100), max(0, i-100), i) for i in range(0, 300, 5)]
    self.assertEqual(target(sm, p), 0.)

  def test_ceiling_slew_lower_targets_and_driver_priority(self):
    sm, p = approach(60)
    target(sm, p)
    limiter = RouteCeiling()
    series = []
    for i in range(80):
      sm.logMonoTime['kisaNavigation'] = 100_000_000_000 + (i//2)*100_000_000
      series.append(limiter.update(sm, 80., 100.01+i*.05, .05))
    self.assertEqual(series[:4], [80.]*4)
    self.assertLess(series[-1], 70.)
    self.assertLessEqual(max(abs(a-b) for a,b in zip(series,series[1:])), .289)
    for cap in (50., 25., 0.):
      self.assertEqual(limiter.update(sm, cap, 104., .05), cap)
    for field in ('gasPressed', 'brakePressed'):
      setattr(sm['carState'], field, True)
      self.assertEqual(limiter.update(sm, 80., 100., .05), 80.)
      setattr(sm['carState'], field, False)
    self.assertEqual(RouteCeiling().update(sm, 80., 101., .05), 80.)

  def test_single_packet_and_disconnect(self):
    sm, p = approach(60)
    target(sm, p)
    limiter = RouteCeiling()
    for i in range(10):
      self.assertEqual(limiter.update(sm, 80., 100.+i*.05, .05), 80.)
    for i in range(40):
      sm.logMonoTime['kisaNavigation'] = 101_000_000_000 + (i//2)*100_000_000
      value = limiter.update(sm, 80., 101.01+i*.05, .05)
    self.assertLess(value, 80.)
    sm['kisaNavigation'].naviConnected = False
    sm['carState'].vEgo = value/3.6
    release = limiter.update(sm, 80., 103., .05)
    self.assertTrue(value <= release <= value+.15)
    for i in range(35):
      release = limiter.update(sm, 80., 103.05+i*.05, .05)
    self.assertEqual(release, 80.)

  def test_approach_against_vision_only(self):
    for source in ('naver-map', 'tmap'):
      old, new = RouteCeiling(), RouteCeiling()
      series = []
      for i in range(136):
        sm, path = approach(300. - i*80/36, 85., source)
        sm.logMonoTime['kisaNavigation'] = 100_000_000_000 + i*100_000_000
        for j in (0., .05):
          now = 100.01+i*.1+j
          target(sm, path, 1)
          self.assertEqual(old.update(sm, 80., now, .05), 80.)
          target(sm, path, 2)
          series.append(new.update(sm, 80., now, .05))
      self.assertLess(series[162], 70.)
      self.assertAlmostEqual(series[-1], 45.7, delta=.5)
      self.assertLessEqual(max(abs(np.diff(series))), .289)
