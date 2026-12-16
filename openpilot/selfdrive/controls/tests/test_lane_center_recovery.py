import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
import numpy as np
s=importlib.util.spec_from_file_location('guard',Path(__file__).parents[1]/'lib/narrow_road_bias.py')
m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
class TestCenterRecovery(unittest.TestCase):
  def setUp(self):
    x=np.linspace(0.,30.,33);self.h=m.LaneCenterRecovery()
    self.md=NS(meta=NS(desire=0,laneChangeState=0),laneLines=[NS(x=x,y=np.zeros(33)),NS(x=x,y=np.full(33,-1.7)),NS(x=x,y=np.full(33,1.3))],laneLineProbs=[0.,.95,.95],laneLineStds=[0.,.1,.1])
    self.cs=NS(vEgo=12.,leftBlinker=False,rightBlinker=False,steeringPressed=False)
    self.path=np.column_stack([x,np.zeros(33),np.zeros(33)])
  def tick(self,**kw):
    a=dict(model=self.md,cs=self.cs,path=self.path,curvature=0.,preference=-.06,enabled=True);a.update(kw)
    return [self.h.update(**a) for _ in range(120)]
  def test_confirmation_rate_and_bound(self):
    a=self.tick();self.assertTrue(all(v==0 for v in a[:9]));self.assertGreaterEqual(min(a),-.06);self.assertLess(a[-1],0.);self.assertLessEqual(max(abs(np.diff(a))),.000501)
  def test_centered(self):
    self.md.laneLines[1].y+=.2;self.md.laneLines[2].y+=.2;self.assertEqual(self.tick()[-1],0.)
  def test_positive_preference(self):self.assertEqual(self.tick(preference=.04)[-1],0.)
  def test_driver(self):
    self.tick();self.cs.steeringPressed=True;self.assertEqual(self.tick()[-1],0.)
  def test_blinker(self):
    self.cs.rightBlinker=True;self.assertEqual(self.tick()[-1],0.)
  def test_uncertain(self):
    self.md.laneLineStds[2]=float('nan');self.assertEqual(self.tick()[-1],0.)
  def test_curve_and_speed(self):
    self.assertEqual(self.tick(curvature=.006)[-1],0.);self.cs.vEgo=25.;self.assertEqual(self.tick()[-1],0.)
  def test_confirmed_middle_bend_at_recorded_speed_recovers_in_both_directions(self):
    self.cs.vEgo = 67.4/3.6
    self.assertEqual(self.tick(curvature=.0012)[-1], 0.)
    self.assertLess(self.tick(curvature=.0012, middle_lane=True)[-1], 0.)
    self.md.laneLines[1].y += .4
    self.md.laneLines[2].y += .4
    self.assertGreater(self.tick(curvature=.0012, middle_lane=True)[-1], 0.)
    self.assertEqual(self.tick(curvature=.0012, middle_lane=False)[-1], 0.)
  def test_yellow_line_recovery_can_start_on_a_narrower_lane(self):
    self.md.laneLines[1].y[:] = -1.58
    self.md.laneLines[2].y[:] = 1.18
    self.md.laneLineStds[1] = .20
    self.md.roadEdgeStds = [1., 1.]
    self.assertEqual(self.tick()[-1], 0.)
    values = self.tick(yellow_left=True)
    self.assertGreaterEqual(min(values), -.050001)
    self.assertLess(values[-1], -.045)
    self.assertLessEqual(max(abs(np.diff(values))), .001501)

  def test_yellow_line_recovery_stops_at_the_total_left_margin(self):
    x = self.path[:,0]
    self.md.roadEdgeStds = [.15, 1.]
    self.md.roadEdges = [NS(x=x, y=np.full_like(x,-2.)), NS(x=x, y=np.full_like(x,4.))]
    self.assertLess(self.tick(yellow_left=True)[-1], 0.)
    self.md.roadEdges[0].y[5] = -1.29
    self.assertEqual(self.tick(yellow_left=True)[-1], 0.)

  def divider_fixture(self):
    x = self.path[:,0]
    self.cs.vEgo = 57.8/3.6
    self.cs.leftLaneLine, self.cs.rightLaneLine = 21, 10
    self.md.laneLines = [NS(x=x, y=np.full_like(x,y)) for y in (-4.88,-1.67,1.22,4.35)]
    self.md.laneLineProbs = [.64,.94,.97,.82]
    self.md.laneLineStds = [.54,.12,.09,.29]
    self.md.roadEdgeStds = [1.9,1.5]

  def test_separated_yellow_geometry_allows_a_bounded_extra_left_recovery(self):
    self.divider_fixture()
    shifts = self.tick(yellow_left=True)
    self.assertEqual(shifts[8], 0.)
    self.assertAlmostEqual(shifts[-1], -.09)
    self.assertLessEqual(max(abs(np.diff(shifts))), .003001)
    self.assertGreaterEqual(self.path[0,1]+shifts[-1]-self.md.laneLines[1].y[0], 1.25+.025+.3*.12)

  def test_yellow_alone_faded_right_neighbor_and_nonparallel_marking_get_no_extra(self):
    for case in ('yellow_only', 'paint_uncertain', 'not_parallel', 'white_left', 'no_neighbor', 'blindspot', 'tight_curve'):
      with self.subTest(case=case):
        self.setUp()
        self.divider_fixture()
        flags = dict(yellow_left=True)
        if case == 'yellow_only':
          self.md.laneLines[0].y[:] = -1.8
        elif case == 'paint_uncertain':
          self.md.laneLineStds[0] = .75
        elif case == 'not_parallel':
          self.md.laneLines[0].y += np.linspace(0.,2.,len(self.path))
        elif case == 'white_left':
          self.cs.leftLaneLine = 11
        elif case == 'no_neighbor':
          self.md.laneLineProbs[3] = .1
        elif case == 'blindspot':
          self.cs.leftBlindspot = True
        else:
          flags['curvature'] = .005
        self.assertGreaterEqual(self.tick(**flags)[-1], -.050001)

  def test_yellow_recovery_never_exceeds_new_boundary_or_disables_driver_override(self):
    self.divider_fixture()
    self.assertAlmostEqual(self.tick(yellow_left=True)[-1], -.09)
    self.path[:,1] = -.30
    self.assertAlmostEqual(self.tick(yellow_left=True)[-1], -.025)
    self.cs.steeringPressed = True
    self.assertEqual(self.tick(yellow_left=True)[0], 0.)

  def test_left_margin(self):
    self.path[:,1]=-.5;self.assertEqual(self.tick()[-1],0.)
  def test_disabled(self):
    self.tick();self.assertEqual(self.tick(enabled=False)[-1],0.)
