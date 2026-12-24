"""Geometry and actual drawing-path checks without a GPU."""
import ast
import math
import importlib.util
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("c4_layout_test", ROOT / "mici/onroad/hud_layout.py")
layout = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = layout
spec.loader.exec_module(layout)


def drawing_class(state, ray, name="HudRenderer"):
  tree = ast.parse((ROOT / "mici/onroad/hud_renderer.py").read_text(encoding="utf-8-sig"))
  methods = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == name)
  wanted = {"_render", "_road_notice", "_draw_set_speed", "_draw_lower_left", "_draw_car_stat", "_fresh_car_state", "_draw_tbt_indicator", "_draw_steering_wheel"} if name == "HudRenderer" else {"_render"}
  methods.body = [n for n in methods.body if isinstance(n, ast.FunctionDef) and n.name in wanted]
  methods.bases = []
  methods.decorator_list = []
  namespace = dict(active_status=lambda now: getattr(state, "tbt_status", {}), rl=ray, ui_state=state, math=math, SET_SPEED_PERSISTENCE=2.5,
                   FONT_SIZES=NS(set_speed=112, max_speed=36), CRUISE_DISABLED_CHAR="-", UIStatus=NS(DISENGAGED=0), time=time, KM_TO_MILE=.621371,
                   LEFT_CENTER=layout.LEFT_CENTER, lower_notice_box=layout.lower_notice_box,
                   left_car_box=layout.left_car_box, gap_bar_boxes=layout.gap_bar_boxes,
                   select_road_notice=layout.select_road_notice,
                   measure_text_cached=lambda f,t,s:NS(x=len(t)*s*.6,y=s))
  exec(compile(ast.Module(body=[methods],type_ignores=[]),str(ROOT / "mici/onroad/hud_renderer.py"),"exec"),namespace)
  return namespace[name]


class LayoutTest(unittest.TestCase):
  def test_external_maneuver_header_does_not_depend_on_map_geometry(self):
    path = ROOT / 'mici/onroad/navigation.py'
    tree = ast.parse(path.read_text(encoding='utf-8'))
    panel = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'NavigationPanel')
    render = next(node for node in panel.body if isinstance(node, ast.FunctionDef) and node.name == 'render_external')
    rl = MagicMock(WHITE='white', Rectangle=NS)
    rl.Rectangle = lambda x, y, width, height: NS(x=x, y=y, width=width, height=height)
    label, arrow = MagicMock(), MagicMock()
    scope = dict(rl=rl, gui_label=label, draw_maneuver=arrow, preview_points=lambda _: (),
                 format_distance=lambda d, **kwargs: f'{d} m', FontWeight=NS(BOLD=0), TextAlignment=NS(CENTER=0))
    exec(compile(ast.Module(body=[render], type_ignores=[]), str(path), 'exec'), scope)
    nav = NS(xTurnInfo=2, xDistToTurn=12, naviSource='naver-map', naviPaths='', szTBTMainText='', szPosRoadName='',
             nGoPosDist=0, nGoPosTime=0)
    scope['render_external'](NS(_draw_road_name=MagicMock(), _muted=0), NS(x=0, y=0, width=156, height=400), nav)
    self.assertEqual(arrow.call_args.args[1], 2)
    self.assertEqual([call.args[1] for call in label.call_args_list], ['12 m'])

  def test_onroad_hud_texture_assets_exist(self):
    for filename in ("hud_renderer.py", "long_indicator.py"):
      source = ROOT / "mici/onroad" / filename
      for call in ast.walk(ast.parse(source.read_text(encoding="utf-8-sig"))):
        if not isinstance(call, ast.Call) or not isinstance(call.func, ast.Attribute) or not call.args:
          continue
        asset = call.args[0]
        if not isinstance(asset, ast.Constant) or not isinstance(asset.value, str):
          continue
        if call.func.attr == "texture":
          path = asset.value
        elif filename == "long_indicator.py" and call.func.attr == "_texture":
          path = f"icons_mici/longitudinal/{asset.value}.png"
        else:
          continue
        with self.subTest(path=path):
          self.assertTrue((ROOT.parent / "assets" / path).is_file(), path)

  def test_shared_center_and_clearance(self):
    for x,y in ((0,0),(15,25)):
      car=layout.left_car_box(x,y,compact=True)
      notice=layout.lower_notice_box(x,y,240)
      self.assertEqual(car[0]+car[2]/2,x+46)
      self.assertEqual(notice[0]+notice[2]/2,x+46)
      self.assertLess(car[1]+car[3],notice[1])
      self.assertLessEqual(notice[1]+notice[3],y+240)
      for bx,by,bw,bh in layout.gap_bar_boxes(x,y,compact=True):
        self.assertEqual(bx+bw/2,x+46)
        self.assertGreater(by,car[1]);self.assertLess(by+bh,car[1]+car[3])
  def test_signal_header_and_inset(self):
    for width in (440,476,536):
      x,y,w,h=layout.signal_box(0,0,width)
      self.assertEqual(y,layout.HEADER_TOP)
      self.assertAlmostEqual(x+w,width-20)
      self.assertGreaterEqual(x,width/2+40+8)
    self.assertIsNone(layout.signal_box(0,0,215))
  def test_map_and_tbt_targets_do_not_include_speed_or_lead(self):
    for dx,dy in ((0,0),(13,27)):
      panel = layout.map_target(dx,dy,536,240,80,156)
      compact = layout.map_target(dx,dy,536,240,80,0)
      for x,y,show,hide in ((299,100,False,False),(300,10,True,False),(455,239,True,False),
                            (456,69,False,False),(456,70,False,True),(535,131,False,True),(500,132,False,False)):
        pt = NS(x=x+dx,y=y+dy)
        self.assertEqual(layout.inside_target(panel,pt),show)
        self.assertEqual(layout.inside_target(compact,pt),hide)
      x,y,w,h = layout.signal_box(dx,dy,300)
      self.assertGreaterEqual(x,dx+139)
      self.assertLess(x+w,dx+300)

  def test_closer_notice_and_tie(self):
    for camera,bump,kind in ((200,100,"BUMP"),(100,200,"CAM"),(100,100,"BUMP")):
      self.assertEqual(layout.select_road_notice(1,50,50,camera,30,bump).kind,kind)
  def test_invalid_notice_and_passed_camera(self):
    self.assertIsNone(layout.select_road_notice(1,50,50,0,0,0))
    self.assertIsNone(layout.select_road_notice(1,50,50,float("nan"),30,float("inf")))
    self.assertEqual(layout.select_road_notice(22,50,30,80,0,0).kind,"BUMP")


class DrawingTest(unittest.TestCase):
  def setUp(self):
    sm=NS(valid={"kisaNavigation":True},alive={"kisaNavigation":True},recv_time={"kisaNavigation":time.monotonic()})
    self.state=NS(sm=sm,xSpdType=1,xSpdLimitOrg=50,xSpdLimit=50,xSpdDist=200,
                  bumpTarget=30,bumpDistance=100,is_metric=True,
                  tpmsPressureFl=35,tpmsPressureFr=35,tpmsPressureRl=35,tpmsPressureRr=35,
                  tpmsUnit=0,brakeLights=True,autoHold=True,cruise_gap=4)
    ray=self.ray=MagicMock()
    ray.Rectangle=lambda x,y,w,h:NS(x=x,y=y,width=w,height=h)
    ray.Vector2=lambda x,y:NS(x=x,y=y)
    ray.Color=lambda *v:v
    self.hud=drawing_class(self.state,ray)()
    self.hud._show_wheel_critical=False;self.hud._can_draw_top_icons=True
    self.hud.setspeed_changed=False;self.hud._font_bold=None
    self.hud.img_speed_bump=NS(width=32,height=22)
    self.hud.img_car=NS(width=56,height=98)
    self.hud._txt_wheel=NS(width=50,height=50)
    self.hud._turn_intent=MagicMock()
    self.hud._draw_steering_wheel=MagicMock()
    self.rect=NS(x=0,y=0,width=476,height=240)
  def test_notice_and_set_speed_keep_sizes_when_combined(self):
    hud = self.hud
    hud._font_semi_bold = hud._font_display = None
    hud._set_speed_alpha_filter = NS(update=lambda active: float(active))
    hud._engaged = hud.is_cruise_set = True
    hud._set_speed_changed_time = 1
    hud.set_speed = 110
    self.state.enabled = self.state.has_longitudinal_control = True
    self.state.desiredSpeed = 80
    self.state.desiredSource = "CAM"
    for width in (300, 476):
      self.rect.width = width
      for target in (30, 0):
        self.state.bumpTarget = target
        self.ray.get_time.return_value = 2
        self.ray.draw_text_ex.reset_mock()
        hud._draw_set_speed(self.rect, False)
        original = [c.args[3] for c in self.ray.draw_text_ex.call_args_list]
        self.assertEqual(original, [54, 45, 25] if width == 300 else [82, 71, 56])
        self.ray.draw_text_ex.reset_mock()
        hud._draw_set_speed(self.rect, True)
        calls = self.ray.draw_text_ex.call_args_list
        self.assertEqual([c.args[3] for c in calls], original)
        self.assertTrue(all(c.args[2].y+c.args[3] <= 149 for c in calls))
        self.assertTrue(hud.setspeed_changed)
        self.ray.draw_text_ex.reset_mock()
        hud._draw_lower_left(self.rect, hud._road_notice(self.rect))
        during = list(self.ray.draw_text_ex.call_args_list)
        self.assertEqual(len(during), 2)
        self.ray.get_time.return_value = 4
        hud._draw_set_speed(self.rect, True)
        self.assertFalse(hud.setspeed_changed)
        self.ray.draw_text_ex.reset_mock()
        hud._draw_lower_left(self.rect, hud._road_notice(self.rect))
        self.assertEqual(during, self.ray.draw_text_ex.call_args_list)

  def test_render_restores_compact_then_full_car(self):
    hud = self.hud
    hud._torque_bar = MagicMock()
    hud._draw_model_source = MagicMock()
    hud._draw_navigation_status = MagicMock()
    hud._draw_car_stat = MagicMock(wraps=hud._draw_car_stat)
    hud._font_semi_bold = hud._font_display = None
    hud._set_speed_alpha_filter = NS(update=lambda active: float(active))
    hud._engaged = hud.is_cruise_set = True
    hud._set_speed_changed_time = 1
    hud.set_speed = 100
    self.state.started = False  # omit unrelated signal and bookmark overlays
    self.state.bumpLearningText = ""
    self.state.enabled = self.state.has_longitudinal_control = True
    self.state.desiredSpeed = 30
    self.state.desiredSource = "BUMP"
    self.ray.get_time.return_value = 2
    hud._render(self.rect)
    hud._draw_car_stat.assert_not_called()
    self.assertEqual([c.args[1] for c in self.ray.draw_text_ex.call_args_list], ["100", "30", "BUMP", "30", "100m"])
    self.ray.get_time.return_value = 4
    hud._render(self.rect)
    hud._draw_car_stat.assert_called_once_with(self.rect, compact=True)
    self.state.bumpTarget = self.state.xSpdDist = 0
    hud._render(self.rect)
    hud._draw_car_stat.assert_called_with(self.rect, compact=False)
    hud._draw_steering_wheel.assert_not_called()
    hud._draw_car_stat.reset_mock()
    hud._show_wheel_critical = True
    hud._render(self.rect)
    hud._draw_car_stat.assert_not_called()
    hud._draw_steering_wheel.assert_called_once()

  def test_steering_rotates_front_only_and_compact_panel_clears_notice(self):
    class SM(dict):
      valid = alive = {"carState": True}
      recv_time = {"carState": time.monotonic()}
    cs = NS(leftBlinkerLamp=False, rightBlinkerLamp=False)
    self.state.sm = SM(carState=cs)
    for compact in (True, False):
      for angle in (-90, 0, 90):
        cs.steeringAngleDeg = angle
        self.ray.reset_mock()
        self.hud._draw_car_stat(self.rect, compact)
        car, wheel = self.ray.draw_texture_pro.call_args_list
        self.assertEqual(car.args[2].width, 32 if compact else 56)
        self.assertEqual(wheel.args[4], -angle)
        for i, call in enumerate(self.ray.draw_line_ex.call_args_list[::3]):
          top, bottom = call.args[:2]
          if i >= 2 or angle == 0:
            self.assertEqual(top.x, bottom.x)
          else:
            self.assertLess((top.x-bottom.x)*angle, 0)
        for call in self.ray.draw_text_ex.call_args_list:
          self.assertLessEqual(call.args[2].y+call.args[3], 149 if compact else 240)

  def test_bump_then_camera_switch(self):
    self.hud._draw_lower_left(self.rect, self.hud._road_notice(self.rect))
    self.assertIs(self.ray.draw_texture_pro.call_args.args[0],self.hud.img_speed_bump)
    self.assertEqual([call.args[1] for call in self.ray.draw_text_ex.call_args_list],["30","100m"])
    self.state.bumpTarget=0
    self.ray.draw_text_ex.reset_mock()
    self.ray.draw_texture_pro.reset_mock()
    self.hud._draw_lower_left(self.rect, self.hud._road_notice(self.rect))
    self.ray.draw_texture_pro.assert_not_called()
    self.assertEqual(self.ray.draw_circle.call_count,2)
    self.assertEqual([call.args[1] for call in self.ray.draw_text_ex.call_args_list],["50","200m"])
    self.hud._draw_steering_wheel.assert_not_called()
  def test_stale_uses_integrated_wheel_and_critical_uses_warning(self):
    self.state.sm.recv_time["kisaNavigation"]-=2
    self.hud._draw_lower_left(self.rect, self.hud._road_notice(self.rect))
    self.hud._draw_steering_wheel.assert_not_called()
    self.state.sm.recv_time["kisaNavigation"]=time.monotonic()
    self.hud._show_wheel_critical=True
    self.hud._draw_lower_left(self.rect, self.hud._road_notice(self.rect))
    self.hud._draw_steering_wheel.assert_called_once()
    self.ray.draw_text_ex.assert_not_called()
  def test_rotating_wheel_and_lane_change_icons_pass_vector_origins(self):
    self.state.sm = {"carState": NS(steeringAngleDeg=15)}
    self.state.status = 1
    self.hud._txt_wheel = NS(width=40, height=38)
    self.hud._wheel_alpha_filter = MagicMock(x=230)
    self.hud._wheel_y_filter = MagicMock(x=0)
    intent = drawing_class(self.state, self.ray, "TurnIntent")()
    intent._rect = self.rect
    intent._turn_intent_direction = 1
    intent._turn_intent_alpha_filter = NS(x=0.8)
    intent._turn_intent_rotation_filter = NS(x=20.0)
    intent._txt_turn_intent_left = NS(width=24, height=30)
    intent._txt_turn_intent_right = NS(width=26, height=30)
    self.hud._turn_intent = NS(render=intent._render)

    type(self.hud)._draw_steering_wheel(self.hud, self.rect)

    turn, wheel = self.ray.draw_texture_pro.call_args_list
    self.assertEqual(turn.args[3:5], (self.ray.Vector2(13, 120), 20.0))
    self.assertEqual(wheel.args[3:5], (self.ray.Vector2(20, 19), -15))
  def test_larger_notice_numbers_fit_below_car(self):
    for kind, speed, distance, min_speed_size, min_distance_size in (
        (22, 30, 80, 40, 28), (1, 50, 140, 37, 28), (1, 110, 1450, 25, 24)):
      with self.subTest(kind=kind, speed=speed, distance=distance):
        self.state.xSpdType = kind
        self.state.xSpdLimitOrg = self.state.xSpdLimit = speed
        self.state.xSpdDist = distance
        self.state.bumpTarget = 0
        self.ray.draw_text_ex.reset_mock()
        self.hud._draw_lower_left(self.rect, self.hud._road_notice(self.rect))
        top, bottom = self.ray.draw_text_ex.call_args_list
        x, y, width, height = layout.lower_notice_box(0, 0, 240)
        for call, minimum in ((top, min_speed_size), (bottom, min_distance_size)):
          _, value, position, size, *_ = call.args
          self.assertGreaterEqual(size, minimum)
          self.assertGreaterEqual(position.x, x)
          self.assertLessEqual(position.x+len(value)*size*.6, x+width)
          self.assertGreaterEqual(position.y, y)
          self.assertLessEqual(position.y+size, y+height)
        self.assertLess(top.args[2].y+top.args[3], bottom.args[2].y)
  def test_tbt_arrow_tracks_command_and_lamp(self):
    cs = NS(canValid=True, leftBlinkerStalk=False, rightBlinkerStalk=False, leftBlinkerLamp=False, rightBlinkerLamp=False)
    class SM(dict):
      valid = alive = {"carState": True}
      recv_time = {"carState": time.monotonic()}
    self.state.sm = SM(carState=cs)
    for width in (300, 456, 476):
      self.rect.x, self.rect.y, self.rect.width = 11, 7, width
      for action, dx in (("left", -1), ("right", 1)):
        for confirmed, lit, rgba in ((False, False, (255,179,46,205)), (True, True, (65,255,139,205)), (True, False, (65,255,139,65))):
          self.state.tbt_status = dict(tbt=True, action=action, lamp_confirmed=confirmed)
          setattr(cs, action+"BlinkerLamp", lit)
          self.ray.draw_triangle_fan.reset_mock()
          self.hud._draw_tbt_indicator(self.rect)
          self.assertEqual(self.ray.draw_triangle_fan.call_count, 2)
          points, count, color = self.ray.draw_triangle_fan.call_args.args
          cx = 11+width/2+8
          self.assertEqual((count, color, points[1]), (len(points), rgba, points[-1]))
          self.assertEqual(abs(points[1].y-points[2].y), 16)
          self.assertEqual([(p.x, p.y) for p in points[4:7]],
                           [(cx+dx*34, 220+dx*18), (cx+dx*52, 220), (cx+dx*34, 220-dx*18)])
    self.ray.draw_triangle_fan.reset_mock()
    for status in ({}, dict(tbt=False, action="left"), dict(tbt=True, action="unknown")):
      self.state.tbt_status = status
      self.hud._draw_tbt_indicator(self.rect)
    self.state.tbt_status = dict(tbt=True, action="right")
    for key in ("leftBlinkerLamp", "rightBlinkerStalk", "canValid"):
      setattr(cs, key, not getattr(cs, key))
      self.hud._draw_tbt_indicator(self.rect)
      setattr(cs, key, not getattr(cs, key))
    self.state.sm.recv_time["carState"] -= 1.
    self.hud._draw_tbt_indicator(self.rect)
    self.ray.draw_triangle_fan.assert_not_called()

  def test_ioniq_lamps_follow_raw_signals_and_clear_on_stale_data(self):
    class SM(dict):
      valid = alive = {"carState": True}
      recv_time = {"carState": time.monotonic()}
    cs = NS(steeringAngleDeg=15, leftBlinker=True, rightBlinker=True)
    self.state.sm = SM(carState=cs)
    for left, right in ((True, False), (False, True), (False, False), (True, True)):
      cs.leftBlinkerLamp, cs.rightBlinkerLamp = left, right
      self.ray.reset_mock()
      self.hud._draw_car_stat(self.rect)
      pixels = self.ray.draw_rectangle_rec.call_args_list
      xs = ([22.2,27.8] if left else []) + ([58.6,64.2] if right else [])
      self.assertEqual(sorted((round(c.args[0].x,1),round(c.args[0].y,1)) for c in pixels), [(x,y) for x in xs for y in (109.6,183.8)])
      self.assertTrue(all(c.args[1] == (255,219,0,255) for c in pixels))
      self.assertEqual(sum(c.args[-1] == (255,38,36,255) for c in self.ray.draw_rectangle_rounded.call_args_list), 2)
    self.state.sm.recv_time["carState"] -= 1.
    self.ray.reset_mock()
    self.hud._draw_car_stat(self.rect)
    self.ray.draw_rectangle_rec.assert_not_called()

  def test_four_slots_fixed_and_own_brake_lamps_preserved(self):
    boxes=[]
    for gap in (1,2,3,4):
      self.ray.draw_rectangle_rounded.reset_mock()
      self.state.cruise_gap=gap
      self.hud._draw_car_stat(self.rect)
      calls=self.ray.draw_rectangle_rounded.call_args_list
      self.assertEqual(len(calls),8)
      rects=[c.args[0] for c in calls]
      self.assertEqual([r.y for r in rects[-4:]],[169,172,175,178])
      self.assertAlmostEqual((rects[1].x+rects[2].x+rects[1].width)/2,46)
      self.assertEqual(sum(c.args[-1] != (59,68,77,255) for c in calls[-4:]), gap)
      self.assertTrue(all(r.width == 20 and r.height == 2 for r in rects[-4:]))
      boxes.append([(r.x,r.y,r.width,r.height) for r in rects[-4:]])
    self.assertTrue(all(box == boxes[0] for box in boxes))


if __name__ == "__main__":
  unittest.main()
