import ast
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

ROOT=Path(__file__).resolve().parents[4]
PATH=ROOT/'opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py'
TREE=ast.parse(PATH.read_text(encoding='utf-8'))
FUNCTION=next(n for n in TREE.body if isinstance(n,ast.FunctionDef) and n.name=='ccnc_lane_color')
ENV={};exec(compile(ast.Module(body=[FUNCTION],type_ignores=[]),str(PATH),'exec'),ENV)
color=ENV['ccnc_lane_color']


class TestCcncLaneHud(unittest.TestCase):
  def test_e2e_overrides_then_restores_saved_display(self):
    fn = next(n for n in TREE.body if isinstance(n, ast.FunctionDef) and n.name == 'ccnc_assist_display')
    scope = {}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), str(PATH), 'exec'), scope)
    display = scope['ccnc_assist_display']
    for mode in (0, 1, 2):
      for guidance in (0, 2):
        for bars in range(1, 5):
          hud = NS(e2eActive=True, guidanceLevel=guidance, leadDistanceBars=bars)
          self.assertEqual(display(mode, True, hud), (True, bars))
          self.assertEqual(display(mode, False, hud), (False, bars))
          hud.e2eActive = False
          saved = mode == 2 or (mode == 1 and guidance == 2)
          self.assertEqual(display(mode, True, hud), (saved, bars))

  def test_gap_graphic_and_hdp_icon_are_independent(self):
    fn = next(n for n in TREE.body if isinstance(n, ast.FunctionDef) and n.name == 'pack_ccnc_display_updates')
    names = {'hdp_gap', "values['DISTANCE']", "values['DISTANCE_CAR']", "values['DISTANCE_SPACING']", "values['HDA_ICON']"}
    assignments = [n for n in ast.walk(fn) if isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) in names]
    code = compile(ast.Module(body=assignments, type_ignores=[]), str(PATH), 'exec')
    for bars in range(1, 5):
      for hdp in (False, True):
        with self.subTest(hdp=hdp, bars=bars):
          values = {}
          exec(code, dict(values=values, hdp_active=hdp, distance_bars=bars, cruise_enabled=True, main_enabled=True))
          self.assertEqual(values['DISTANCE'], bars)
          self.assertEqual(values['HDA_ICON'], 5 if hdp else 2)
          self.assertEqual((values['DISTANCE_CAR'], values['DISTANCE_SPACING']),
                           (3, 5) if hdp and bars == 4 else (2, 1))

  def test_ccnc_lead_position_tracks_distance_without_changing_hdp_gap(self):
    import copy
    import numpy as np
    from opendbc.can.packer import CANPacker

    packer = CANPacker(str(ROOT / 'opendbc_repo/opendbc/dbc/generator/hyundai/hyundai_canfd.dbc'))
    names = {'ccnc_assist_display', 'ccnc_lane_color', '_clear_ccnc_alerts', '_make_ccnc_values', 'pack_ccnc_display_updates'}
    nodes = [n for n in TREE.body if isinstance(n, ast.FunctionDef) and n.name in names]
    scope = dict(copy=copy, np=np, Params=lambda: NS(get=lambda key: 2), CV=NS(MS_TO_KPH=3.6),
                 HyundaiFlags=NS(CANFD_CAMERA_SCC=NS(value=1)))
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(PATH), 'exec'), scope)
    state = NS(cruiseState=NS(available=True), latEnabled=True, steeringAngleDeg=0., oemLaneChangeStateValid=False,
               leftOemLaneChangeReady=False, rightOemLaneChangeReady=False, leftLaneLine=11, rightLaneLine=11,
               leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False)
    cs = NS(MD=None, out=state, lfahda_cluster_info=None, is_metric=True, softHoldActive=0, paddle_button_prev=0,
            adrv_info_161=dict(ALERTS_2=0, ALERTS_3=0, ALERTS_5=0), adrv_info_200=None, adrv_info_1ea=None,
            adrv_info_162=dict(LEAD=3, LEAD_DISTANCE=55., LEAD_LEFT=0, LEAD_RIGHT=0,
                              LEAD_LEFT_REAR_STATUS=0, LEAD_RIGHT_REAR_STATUS=0))
    hud = NS(leadDistanceBars=4, e2eActive=True, guidanceLevel=0, setSpeed=20., leftLaneVisible=True,
             rightLaneVisible=True, leftLaneDepart=False, rightLaneDepart=False, leadRadar=1, leadRelSpeed=0.)
    for visible, distance, expected in ((True, 38.7, 387), (True, 12.4, 124), (True, 12.7, 127),
                                        (False, 12.7, 0), (True, float('nan'), 0), (True, -1., 0), (True, 220., 2047)):
      hud.leadVisible, hud.leadDistance = visible, distance
      frames = scope['pack_ccnc_display_updates'](NS(flags=1), packer, NS(ECAN=0), 5, NS(enabled=True, latActive=True),
                                                  cs, hud, 0, False, False, 0)
      data = {addr: payload for addr, payload, _ in frames}
      def raw(addr, name):
        return packer.dbc.addr_to_msg[addr].sigs[name].get_raw_value(data[addr])
      self.assertEqual((raw(353, 'DISTANCE'), raw(353, 'DISTANCE_SPACING')), (4, 5))
      self.assertEqual(raw(353, 'TARGET_DISTANCE'), expected)
      self.assertEqual(raw(354, 'LEAD_DISTANCE'), expected)
      self.assertEqual(bool(raw(353, 'TARGET')), bool(expected))
      self.assertEqual(bool(raw(354, 'LEAD')), bool(expected))

  def test_fresh_left_and_right_ready_are_green(self):
    self.assertEqual(color(11,True,False,True,True,0),6)
    self.assertEqual(color(14,True,False,True,True,0),6)

  def test_unready_or_stale_falls_back_to_painted_color(self):
    self.assertEqual(color(11,True,False,False,True,0),2)
    self.assertEqual(color(11,True,False,True,False,0),2)

  def test_yellow_edge_hidden_and_departure_have_priority(self):
    self.assertEqual(color(21,True,False,True,True,0),4)
    self.assertEqual(color(13,True,False,True,True,0),2)
    self.assertEqual(color(11,False,False,True,True,0),0)
    self.assertEqual(color(11,True,True,True,True,0),4)
    self.assertEqual(color(11,True,True,True,True,50),1)

  def test_actual_ccnc_assignments_use_independent_ready_sides(self):
    fn=next(n for n in TREE.body if isinstance(n,ast.FunctionDef) and n.name=='pack_ccnc_display_updates')
    assignments=[]
    for n in ast.walk(fn):
      if isinstance(n,ast.Assign) and any(ast.unparse(t) in
        ('ready_valid', "values['LANELINE_LEFT']", "values['LANELINE_RIGHT']") for t in n.targets):assignments.append(n)
    self.assertEqual(len(assignments),3)
    env=dict(ENV,CS=NS(out=NS(oemLaneChangeStateValid=True,leftOemLaneChangeReady=True,
             rightOemLaneChangeReady=False,leftLaneLine=11,rightLaneLine=11)),
             hud_control=NS(leftLaneVisible=True,rightLaneVisible=True,leftLaneDepart=False,rightLaneDepart=False),
             values={},frame=0)
    exec(compile(ast.Module(body=assignments,type_ignores=[]),str(PATH),'exec'),env)
    self.assertEqual(env['values'],{'LANELINE_LEFT':6,'LANELINE_RIGHT':2})


if __name__=='__main__':unittest.main()
