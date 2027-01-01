"""Secondary live bumps compete with a main camera without replacing its state."""
import ast
import importlib.util
from pathlib import Path
import math
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock
from openpilot.selfdrive.kisapilot.bump_approach import BumpApproach
from openpilot.selfdrive.kisapilot.nav_source import section_target

ROOT=Path(__file__).parents[2]
PATH=ROOT/'kisapilot/nav_guidance.py'
TREE=ast.parse(PATH.read_text(encoding='utf8'))
SERV=next(n for n in TREE.body if isinstance(n,ast.ClassDef) and any(isinstance(m,ast.FunctionDef) and m.name=='_update_sdi' for m in n.body))
UPDATE=next(n for n in SERV.body if isinstance(n,ast.FunctionDef) and n.name=='update_navi')
METHODS={'_update_sdi','_live_plus_bump','_plus_bump_speed','_ui_bump_notice','calculate_current_speed','calculate_bump_speed'}
body=[n for n in SERV.body if isinstance(n,ast.FunctionDef) and n.name in METHODS]
cls=ast.ClassDef(name='RealMethods',bases=[],keywords=[],body=body,decorator_list=[]);ast.fix_missing_locations(cls)
ENV={'math':math,'section_target':section_target,'BumpApproach':BumpApproach};exec(compile(ast.Module(body=[cls],type_ignores=[]),str(PATH),'exec'),ENV)


def instance():
  h=ENV['RealMethods']()
  h.nSdiType=0;h.nSdiSpeedLimit=50;h.nSdiDist=398;h.nSdiBlockType=-1
  h.nSdiBlockSpeed=h.nSdiBlockDist=0
  h.nSdiPlusBlockType=-1;h.nSdiPlusBlockSpeed=h.nSdiPlusBlockDist=0
  h.nSdiPlusType=22;h.nSdiPlusDist=16;h.autoNaviSpeedCtrlMode=2;h.autoNaviSpeedSafetyFactor=1.01
  h.roadcate=3;h.autoNaviSpeedBumpSpeed=30.;h.autoNaviSpeedBumpTime=4.;h.autoNaviSpeedDecelRate=1.2
  h.autoNaviSpeedCtrlEnd=9.;h.guidance_level=2;h.last_update_gps_time_navi=100.
  h.bump_display=None;h.bump_memory=NS(position=None);h.bump_passage=NS(matches=MagicMock(return_value=False),event=None)
  h.autoTurnControl=0;h.xTurnInfo=h.xTurnInfoNext=-1;h.xDistToTurn=h.xDistToTurnNext=1000
  h.update_auto_turn=lambda *a:(250.,'none',0,0)
  h._turn_progress_speed=lambda sm,now,target:target
  h._update_sdi()
  return h


start=next(i for i,n in enumerate(UPDATE.body) if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id=='learned_bump_speed')
end=next(i for i,n in enumerate(UPDATE.body) if isinstance(n,ast.Assign) and isinstance(n.targets[0],ast.Name) and n.targets[0].id=='speed_n_sources')
CAP_BLOCK=compile(ast.Module(body=UPDATE.body[start:end+1],type_ignores=[]),str(PATH),'exec')


def caps(h,now=100.,passed=False):
  env=dict(self=h,bump_now=now,v_ego=10.,v_ego_kph=36.,nav_bump_passed=passed,CS=NS(speedLimit=0,speedLimitDistance=0),
           sm=None,limit_speed=40.)
  exec(CAP_BLOCK,env)
  return min(env['speed_n_sources'],key=lambda item:item[0]),env


class TestSecondaryBump(unittest.TestCase):
  def test_reviewed_site_outlives_early_map_expiry_and_next_bump(self):
    from openpilot.selfdrive.kisapilot.bump_learning import offset
    from openpilot.selfdrive.kisapilot.reviewed_bump import ReviewedBump

    tracker = ReviewedBump(dict(lat=37., lon=127., heading=0.))
    h = instance()
    h.nSdiPlusType = -1
    h.xSpdType, h.xSpdLimit = 22, 30
    for i in range(100):
      now = 100.+i*.1
      distance = 80.-i
      nav = distance-12 if distance > 20 else None if distance > 16 else distance+125
      h.xSpdDist = nav or 0
      fix = (now, *offset(37., 127., 0., -distance), 0.)
      h.reviewed_notice = tracker.update(now, fix, 1.7, 10., nav, 30., enabled=True)
      best, result = caps(h, now)
      if -14 <= distance <= 14:
        self.assertEqual(best, (20., 'bump'))
        self.assertAlmostEqual(result['bump_control_distance'], max(0., distance), places=5)
        self.assertEqual(result['bump_control_target'], 20.)
        self.assertEqual(h._ui_bump_notice(now, 10.)[0], 20)
      if distance < -15:
        self.assertIsNone(h.reviewed_notice)
        self.assertEqual(h.xSpdDist, nav)
        self.assertEqual(best, (40., 'road'))

  def test_packet_arriving_during_memory_update_keeps_reviewed_notice(self):
    from openpilot.selfdrive.kisapilot.bump_learning import offset
    from openpilot.selfdrive.kisapilot.reviewed_bump import ReviewedBump
    h = instance()
    h.reviewed_site = ReviewedBump(dict(lat=37., lon=127., heading=0.))
    h.navi_source = 'naver-map'
    index = next(i for i, node in enumerate(UPDATE.body) if isinstance(node, ast.Assign)
                 and getattr(node.targets[0], 'id', None) == 'packet')
    block = compile(ast.Module(body=UPDATE.body[index:index+3], type_ignores=[]), str(PATH), 'exec')
    for i in range(55):
      now, distance = 100.+i*.1, 40.-i*.8
      h.navigation_packet_stamp = now-.002
      h.bump_memory.position = (now-.01, *offset(37., 127., 0., -distance), 0.)
      exec(block, dict(self=h, CS=NS(canValid=True), learning_enabled=True, gps=NS(horizontalAccuracy=1.5),
                       time=NS(monotonic=lambda:now), bump_now=now-.005, nav_distance=distance-12., v_ego=8.))
      if i > 4:
        self.assertEqual(h.reviewed_notice[0], 20.)

  def test_opposing_approach_requires_its_own_marker_and_lane(self):
    from openpilot.selfdrive.kisapilot.bump_learning import offset
    from openpilot.selfdrive.kisapilot.reviewed_bump import ReviewedBump
    site = dict(lat=37., lon=127., heading=0.)
    for lateral, marker, expected in ((-3., True, True), (-3., False, False), (0., True, False),
                                      (3., True, False), (-7., True, False)):
      tracker = ReviewedBump(site)
      for i in range(8):
        now = 100.+i*.1
        lat, lon = offset(37., 127., 0., 70.-i)
        fix = (now, *offset(lat, lon, 90., lateral), 180.)
        notice = tracker.update(now, fix, 1.5, 10., 60.-i if marker else None, 30., enabled=True)
      self.assertEqual(notice is not None, expected)
      if expected:
        self.assertEqual(notice[0], 20.)

  def test_reviewed_turn_prevents_reacceleration_before_normal_ramp(self):
    profile = BumpApproach()
    for i, speed in enumerate((20.7, 24., 29., 34.)):
      args = (100.+.1*i, 74.-i, 20., speed, 1.5, 1.5, .8)
      self.assertEqual(profile.update(*args, 'reviewed', cruise_speed=40.), 20.)
      self.assertGreater(profile.update(*args, 'main', cruise_speed=40.), 20.)
    self.assertEqual(BumpApproach().update(100., 74., 20., 35., 1.5, 1.5, .8, 'reviewed', 40.), 35.)

  def test_reviewed_notice_never_raises_a_lower_limit(self):
    h = instance()
    h.xSpdLimit = 15.
    h.xSpdDist = 3.
    h.reviewed_notice = (20., 5.)
    self.assertEqual(caps(h)[0], (15., 'cam'))

  def test_reviewed_site_needs_live_directional_evidence(self):
    from openpilot.selfdrive.kisapilot.bump_learning import offset
    from openpilot.selfdrive.kisapilot.reviewed_bump import ReviewedBump, load_reviewed_site

    self.assertIsNone(load_reviewed_site('unrelated-device'))
    site = dict(lat=37., lon=127., heading=0.)
    for case in ('good', 'wrong_direction', 'adjacent', 'stale', 'no_nav', 'next', 'late', 'disabled', 'poor_fix'):
      with self.subTest(case=case):
        tracker = ReviewedBump(site)
        for i in range(6):
          now = 10.+.1*i
          d = (20. if case == 'late' else 65.)-i
          lat, lon = offset(37., 127., 0., -d)
          if case == 'adjacent':
            lat, lon = offset(lat, lon, 90., 4.)
          fix = (now-1 if case == 'stale' else now, lat, lon, 180. if case == 'wrong_direction' else 0.)
          nav = None if case == 'no_nav' else 145. if case == 'next' else d-10.
          result = tracker.update(now, fix, 4. if case == 'poor_fix' else 1., 10., nav, 17., enabled=case != 'disabled')
        if case == 'good':
          self.assertEqual(result[0], 17.)
          self.assertIsNone(tracker.update(now+.1, None, 1., 10., nav, 17., enabled=True))
        else:
          self.assertIsNone(result)

  def test_recorded_camera_and_bump_case_now_selects_30(self):
    h=instance();best,env=caps(h)
    self.assertEqual(best,(30.,'bump'))
    self.assertEqual((h.xSpdType,h.xSpdDist,h.xSpdLimit),(0,398,50.5))
    self.assertEqual(h._ui_bump_notice(100.,10.),(30,16))
  def test_near_lower_speed_camera_keeps_its_cap(self):
    h=instance();h.nSdiSpeedLimit=20;h.nSdiDist=5;h._update_sdi()
    self.assertEqual(caps(h)[0],(20.2,'cam'))
  def test_no_bump_keeps_main_camera_and_road_behavior(self):
    h=instance();h.nSdiPlusType=-1
    self.assertEqual(caps(h)[0],(40.,'road'))
  def test_switching_learning_off_does_not_remove_live_cap(self):
    h=instance();h.bump_display=None
    self.assertEqual(h._plus_bump_speed(100.,10.),30.)
  def test_disabled_mode_and_highways_do_not_add_control_cap(self):
    for key,value in (('autoNaviSpeedCtrlMode',0),('autoNaviSpeedCtrlMode',1),('roadcate',0),('roadcate',1)):
      h=instance();setattr(h,key,value)
      self.assertEqual(h._plus_bump_speed(100.,10.),250.)
  def test_stale_future_and_inactive_data_are_rejected(self):
    for now in (99.9,103.01):
      self.assertIsNone(instance()._live_plus_bump(now,10.))
    h=instance();h.guidance_level=1
    self.assertIsNone(h._live_plus_bump(100.,10.))
  def test_bad_measurements_are_rejected(self):
    for distance in (0,-1,math.nan,math.inf):
      h=instance();h.nSdiPlusDist=distance
      self.assertIsNone(h._live_plus_bump(100.,10.))
    h=instance();h.autoNaviSpeedBumpSpeed=math.nan
    self.assertIsNone(h._live_plus_bump(100.,10.))
  def test_receipt_age_compensates_distance(self):
    h=instance();h.nSdiPlusDist=35
    self.assertAlmostEqual(h._live_plus_bump(101.,10.)['distance'],25.)
    self.assertGreater(h._plus_bump_speed(100.,10.),h._plus_bump_speed(101.,10.))
  def test_hold_at_crossing_then_release_after_allowance(self):
    h=instance();h.nSdiPlusDist=10
    self.assertEqual(h._plus_bump_speed(101.,10.),30.)
    self.assertEqual(h._plus_bump_speed(101.5,10.),30.)
    self.assertEqual(h._plus_bump_speed(101.9,10.),250.)
  def test_matching_learned_target_is_retained(self):
    h=instance();h.nSdiPlusDist=5.;h.bump_display={'target':20.,'distance':5.}
    self.assertEqual(h._plus_bump_speed(100.,10.),20.)
    h.bump_display={'target':35.,'distance':5.}
    self.assertEqual(h._plus_bump_speed(100.,10.),35.)
    h.bump_display={'target':20.,'distance':100.}
    self.assertEqual(h._plus_bump_speed(100.,10.),30.)
  def test_main_notice_is_available_without_learning(self):
    h=instance()
    h.nSdiType=22;h.nSdiPlusType=-1;h.nSdiDist=40;h._update_sdi()
    self.assertEqual(h._ui_bump_notice(100.,10.),(30,40))
    h._nav_bump_passed=True
    self.assertEqual(h._ui_bump_notice(100.,10.),(0,0))

  def test_main_bump_still_uses_existing_target(self):
    h=instance();h.nSdiType=22;h.nSdiPlusType=-1;h.nSdiDist=10;h._update_sdi()
    self.assertEqual(caps(h)[0],(30.,'bump'))
  def test_bump_approach_starts_later_than_camera_curve(self):
    h=instance();h.autoNaviSpeedBumpTime=2.
    # At 60 km/h the old curve has already started slowing at 95 m;
    # the new bump-only curve can still retain that speed here.
    old=h.calculate_current_speed(95.,30.,2.,1.2)
    self.assertLess(old,60.)
    self.assertGreater(h.calculate_bump_speed(95.,30.),60.)
  def test_bump_curve_is_continuous_and_reaches_target_before_location(self):
    h=instance()
    for target in (20.,30.,40.):
      margin=target/3.6*1.5
      self.assertAlmostEqual(h.calculate_bump_speed(margin,target),target)
      self.assertEqual(h.calculate_bump_speed(0.,target),target)
      self.assertLess(h.calculate_bump_speed(margin+.01,target)-target,.02)
      speeds=[h.calculate_bump_speed(d,target) for d in range(151)]
      self.assertTrue(all(a<=b for a,b in zip(speeds,speeds[1:])))
  def test_response_allowance_starts_progressive_cap_before_uncompensated_trigger(self):
    h=instance();h.bump_response_time=.8
    # At 60 km/h, 95 m is still outside the old 82 m admission point.
    self.assertGreater(h.calculate_current_speed(95.,30.,1.5,1.5),60.)
    early_cap = h.calculate_bump_speed(95.,30.,60.,100.,'main')
    self.assertAlmostEqual(early_cap,60.)
    self.assertTrue(30. < h.calculate_bump_speed(93.,30.,55.,100.1,'main') < early_cap)
    # Camera speed calculations are not advanced by bump response allowance.
    self.assertAlmostEqual(h.calculate_current_speed(95.,30.,2.,1.2),
                           math.sqrt((30./3.6)**2+2.*1.2*(95.-30./3.6*2.))*3.6)

  def test_secondary_bump_uses_corrected_position_for_control_and_display(self):
    h = instance()
    h.nSdiPlusDist = 45.
    h.bump_display = {'source':'navigation','target':35.,'distance':37.,'position_corrected':True}
    h.calculate_bump_speed = MagicMock(return_value=40.)
    self.assertEqual(h._plus_bump_speed(100.,10.),40.)
    h.calculate_bump_speed.assert_called_once_with(37.,35.,36.,100.,'plus')
    self.assertEqual(h._ui_bump_notice(100.,10.),(35,37))

  def test_sensor_passage_releases_secondary_without_dropping_camera(self):
    h=instance()
    spec=importlib.util.spec_from_file_location('openpilot.selfdrive.kisapilot.bump_learning',ROOT/'kisapilot/bump_learning.py')
    module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
    h.bump_memory.position=(100.,37.,127.,0.);h.bump_passage.matches.return_value=True
    self.assertEqual(h._plus_bump_speed(100.,10.),250.)
    self.assertEqual(h._ui_bump_notice(100.,10.),(0,0))
    self.assertEqual(caps(h)[0],(40.,'road'))
    self.assertEqual(h.xSpdType,0)
    h.nSdiSpeedLimit=20;h.nSdiDist=5;h._update_sdi()
    self.assertEqual(caps(h)[0],(20.2,'cam'))
  def test_secondary_passage_input_does_not_replace_primary_nav_distance(self):
    names = ('nav_distance', 'map_passage_distance', 'passage_distance')
    nodes = [n for n in UPDATE.body if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
             and n.targets[0].id in names]
    env=dict(self=instance(),plus_distance=16.)
    exec(compile(ast.Module(body=nodes,type_ignores=[]),str(PATH),'exec'),env)
    self.assertIsNone(env['nav_distance']);self.assertEqual(env['passage_distance'],16.)


if __name__=='__main__':unittest.main()
