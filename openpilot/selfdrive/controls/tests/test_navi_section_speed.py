"""Packet selection regressions without Linux sockets or vehicle hardware."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest

from openpilot.selfdrive.kisapilot.nav_diagnostics import debug_record
from openpilot.selfdrive.kisapilot.nav_source import NaviSourceMux, SectionAverage, fresh_section_average, naver_section_average, section_target

source = Path(__file__).resolve().parents[2] / 'kisapilot' / 'nav_guidance.py'
tree = ast.parse(source.read_text(encoding='utf8'))
methods = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and
           n.name in ('_update_sdi', '_apply_speed_overrides', '_write_section_average')]
namespace = dict(fresh_section_average=fresh_section_average, section_target=section_target)
exec(compile(ast.Module(body=methods, type_ignores=[]), str(source), 'exec'), namespace)
select = namespace['_update_sdi']


def packet(**changes):
  values = dict(nSdiType=4, nSdiSpeedLimit=80, nSdiDist=0, nSdiBlockType=2,
                nSdiBlockSpeed=80, nSdiBlockDist=1200, nSdiPlusType=-1, nSdiPlusDist=0,
                nSdiPlusBlockType=-1, nSdiPlusBlockSpeed=0, nSdiPlusBlockDist=0,
                roadcate=0, autoNaviSpeedCtrlMode=2, autoNaviSpeedSafetyFactor=1.,
                autoNaviSpeedBumpSpeed=30)
  values.update(changes)
  return SimpleNamespace(**values)


class TestSectionAverage(unittest.TestCase):
  def setUp(self):
    self.rg = dict(vpPosPointLat=37., vpPosPointLon=127., nRoadLimitSpeed=100, nSdiBlockType=2,
                   nSdiBlockSpeed=100, nSdiBlockDist=1234)
    self.progress = dict(average_valid=True, average_kph=90.25, remaining_m=1233.6)
    self.row = dict(type=4, limit=100, section=self.progress)
    self.packet = dict(source='naver-map', raw_naver=dict(safety=[self.row]), rgdata=self.rg)
    self.now, self.received = 10., []
    self.mux = NaviSourceMux(self.received.append, lambda *_: None, clock=lambda: self.now)
    self.mux.open('phone', ('phone', 1))

  def test_average_survives_selection_and_expires_without_changing_the_limit(self):
    self.mux.feed('phone', self.packet)
    packet_out = self.received[-1]
    info = packet_out['rgdata']
    self.assertEqual(info['nSdiBlockSpeed'], 100)
    self.assertNotIn('_section_average', self.rg)
    state = SimpleNamespace(section_average=info['_section_average'], guidance_level=4, xSpdType=4, xSpdDist=1234,
                            xSpdLimit_org=100, section_speed_limit=100, section_distance=1234)
    nav = SimpleNamespace(naviSource='naver-map')
    write = namespace['_write_section_average']
    write(state, nav, 10.1)
    self.assertTrue(nav.sectionAverageValid)
    self.assertEqual(nav.sectionAverageKph, 90.25)
    record = debug_record('rgdata', packet_out, 1, lambda: 10.1, lambda rg, raw: rg, None, str)
    self.assertTrue(any('Section average' in line for line in record['lines']))
    for stamp, source_name, distance in ((9., 'naver-map', 10), (12.5, 'naver-map', 10),
                                         (11., 'tmap', 10), (11., 'naver-map', 0)):
      nav.naviSource, state.xSpdDist = source_name, distance
      write(state, nav, stamp)
      self.assertFalse(nav.sectionAverageValid)
      self.assertEqual(nav.sectionAverageKph, 0.)
    self.progress['average_valid'] = False
    self.mux.feed('phone', self.packet)
    self.assertNotIn('_section_average', self.received[-1]['rgdata'])

  def test_requires_matching_active_section_and_valid_average(self):
    for bad in (None, False, '90', -1, float('nan'), float('inf'), 301):
      self.progress['average_kph'] = bad
      self.assertIsNone(naver_section_average(self.packet, self.rg))
    self.progress['average_kph'] = 0
    self.assertEqual(naver_section_average(self.packet, self.rg), 0.)
    for change in (dict(source='tmap'), dict(simulation=True), dict(raw_naver=None),
                   dict(raw_naver=dict(safety=[self.row, self.row]))):
      self.assertIsNone(naver_section_average(dict(self.packet, **change), self.rg))
    for change in (dict(nSdiBlockType=1), dict(nSdiBlockSpeed=80), dict(nSdiBlockDist=1235)):
      self.assertIsNone(naver_section_average(self.packet, dict(self.rg, **change)))

  def test_cached_guidance_does_not_refresh_the_average(self):
    self.mux.open('primary', ('other', 2))
    self.mux.feed('primary', dict(source='tmap', rgdata=self.rg))
    self.mux.feed('phone', self.packet)
    self.now += 3.
    self.mux.close('primary')
    sample = self.received[-1]['rgdata']['_section_average']
    self.assertEqual(sample, SectionAverage(10., 'naver-map', 100, 1234, 90.25))
    self.assertIsNone(fresh_section_average(sample, self.now))


class TestSectionSpeed(unittest.TestCase):
  def test_camera_caps_survive_manual_and_stored_pedal_overrides(self):
    apply_override = namespace['_apply_speed_overrides']
    for name in ('cam', 'section', 'hda', 'police', 'bump'):
      for gas in (0, 55):
        for cap in (30, 42, 80):
          state = SimpleNamespace(gas_override_speed=gas, desired_speed_vcruise=45)
          speed, source_name = apply_override(state, min(40, cap), name if cap <= 40 else 'road', cap, name)
          self.assertEqual(speed, min(cap, gas or 45))
          if cap < (gas or 45):
            self.assertEqual(source_name, name)

  def test_end_camera_without_primary_speed_keeps_section(self):
    s = packet(nSdiType=3, nSdiSpeedLimit=0, nSdiDist=350, nSdiBlockType=3, nSdiBlockDist=350)
    select(s)
    self.assertEqual((s.xSpdType, s.xSpdLimit, s.xSpdDist), (4, 80, 350))

  def test_other_sign_does_not_release_section(self):
    s = packet(nSdiType=17, nSdiSpeedLimit=0)
    select(s)
    self.assertEqual((s.xSpdType, s.xSpdLimit), (4, 80))

  def test_lower_camera_and_section_cap_are_both_retained(self):
    s = packet(nSdiType=1, nSdiSpeedLimit=60, nSdiDist=400)
    select(s)
    self.assertEqual((s.xSpdType, s.xSpdLimit, s.xSpdDist), (1, 60, 400))
    self.assertEqual(s.section_speed_limit, 80)

  def test_secondary_section_is_independent(self):
    s = packet(nSdiType=17, nSdiSpeedLimit=0, nSdiBlockType=0,
               nSdiPlusBlockType=3, nSdiPlusBlockSpeed=80, nSdiPlusBlockDist=75)
    select(s)
    self.assertEqual((s.xSpdType, s.xSpdLimit, s.xSpdDist), (4, 80, 75))

  def test_start_camera_keeps_distance_based_approach(self):
    s = packet(nSdiType=2, nSdiDist=400, nSdiBlockType=1)
    select(s)
    self.assertEqual((s.xSpdType, s.xSpdDist), (2, 400))

  def test_missing_completed_and_disabled_sections_do_not_latch(self):
    for change in [dict(nSdiBlockType=0), dict(nSdiBlockDist=0),
                   dict(nSdiBlockSpeed=0), dict(autoNaviSpeedCtrlMode=0)]:
      s = packet(nSdiType=17, nSdiSpeedLimit=0, **change)
      select(s)
      self.assertEqual((s.section_speed_limit, s.xSpdLimit), (0, 0))


if __name__ == '__main__':
  unittest.main()
