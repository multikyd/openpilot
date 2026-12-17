import ast
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock


class TestNavSourceBadge(unittest.TestCase):
  def draw(self, source, connected=True, age=0.1, highway=False, *, mode=0, lat=False, active=False, car_age=.1, auto_gap=0, plan_age=.1):
    path = Path(__file__).resolve().parents[1] / 'mici/onroad/hud_renderer.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'HudRenderer')
    cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '_draw_navigation_status']
    cls.bases = []
    class SM(dict):
      valid = {'kisaNavigation': True}
      alive = {'kisaNavigation': True}
      recv_frame = {'kisaNavigation': 20}
      recv_time = {'kisaNavigation': 100.-age}
    sm = SM(kisaNavigation=NS(naviConnected=connected, naviHighway=highway, naviSource=source))
    sm['carState'] = NS(e2eRequested=bool(mode), e2eMode=mode, latEnabled=lat)
    sm['controlsState'] = NS(e2eActive=active, e2eMode=mode if active else 0)
    sm['longitudinalPlan'] = NS(e2eLongActive=active, e2eAutoGap=auto_gap)
    for key in ('carState', 'controlsState', 'longitudinalPlan'):
      sm.valid[key] = sm.alive[key] = True
      sm.recv_frame[key] = 20
      sm.recv_time[key] = 100.-(plan_age if key == 'longitudinalPlan' else car_age)
    ray = MagicMock()
    ray.Vector2 = lambda x, y: NS(x=x, y=y)
    state = NS(sm=sm, started=True, started_frame=10)
    env = dict(rl=ray, ui_state=state, time=NS(monotonic=lambda: 100.), HEADER_TOP=4,
               measure_text_cached=lambda font, text, size: NS(x=len(text)*size*(.78 if text == 'NAV' else .6)))
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(path), 'exec'), env)
    hud = env['HudRenderer']()
    hud._can_draw_top_icons = True
    hud._font_bold = None
    hud._draw_navigation_status(NS(x=0, y=0, width=536))
    return ray

  def test_gap_selection_keeps_e2e_label_and_nav_baseline(self):
    for mode, gap, age in ((2, 1, .1), (3, 2, .1), (3, 3, .1), (3, 0, .1), (1, 1, .1), (3, 2, .3)):
      ray = self.draw('tmap', highway=True, mode=mode, lat=True, active=True, auto_gap=gap, plan_age=age)
      self.assertEqual([c.args[1] for c in ray.draw_text_ex.call_args_list], ['NAV', 'E2E', 'T', 'HWay'])
      nav, e2e = (call.args for call in ray.draw_text_ex.call_args_list[:2])
      self.assertEqual(nav[2].y, e2e[2].y)
      self.assertEqual(nav[3], e2e[3])

  def test_e2e_badge_without_axis_suffix(self):
    for mode, lat, active in ((1, True, False), (3, True, False), (2, False, True), (3, False, True), (3, True, True)):
      ray = self.draw('tmap', highway=True, mode=mode, lat=lat, active=active)
      self.assertEqual([c.args[1] for c in ray.draw_text_ex.call_args_list], ['NAV', 'E2E', 'T', 'HWay'])

  def test_e2e_badge_hidden_when_off_stale_or_waiting_for_long(self):
    for mode, lat, active, age in ((0, True, True, .1), (3, False, False, .1), (2, True, False, .1), (1, True, True, .3)):
      ray = self.draw('', mode=mode, lat=lat, active=active, car_age=age)
      self.assertEqual([c.args[1] for c in ray.draw_text_ex.call_args_list], ['NAV'])

  def test_selected_provider_is_a_circle(self):
    for source, letter in (('naver-map', 'N'), ('tmap', 'T')):
      ray = self.draw(source, highway=True)
      self.assertEqual([c.args[1] for c in ray.draw_text_ex.call_args_list], ['NAV', letter, 'HWay'])
      ray.draw_circle_v.assert_called_once()
      self.assertEqual(ray.draw_circle_v.call_args.args[1], 14)

  def test_stale_and_disconnected_have_no_badge(self):
    for source, connected, age in (('tmap', False, .1), ('naver-map', True, 2.), ('', False, .1)):
      ray = self.draw(source, connected, age)
      ray.draw_circle_v.assert_not_called()
      self.assertEqual([c.args[1] for c in ray.draw_text_ex.call_args_list], [])


  def test_disconnected_keeps_e2e(self):
    ray = self.draw('tmap', connected=False, mode=3, lat=True, active=True)
    self.assertEqual([c.args[1] for c in ray.draw_text_ex.call_args_list], ['E2E'])


if __name__ == '__main__':
  unittest.main()
