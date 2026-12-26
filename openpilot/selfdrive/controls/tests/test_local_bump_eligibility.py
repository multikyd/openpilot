import ast
from pathlib import Path
import unittest
from openpilot.selfdrive.kisapilot.bump_learning import BumpMemory, offset

class TestLocalBumpEligibility(unittest.TestCase):
  def make(self, passes=0, impact=False, cap=50, cross=0, physical=0):
    m=BumpMemory();lat,lon=offset(37.,127.,0.,40)
    if cross:lat,lon=offset(lat,lon,90.,cross)
    m.records=[dict(lat=lat,lon=lon,heading=0.,target=30,confirmed=True,passes=passes,smooth=0,
                    impact_learned=impact,manual_cap=cap,physical_passes=physical)]
    m.gps(100.,37.,127.,0.,1.)
    return m

  def test_navigation_cache_alone_does_not_slow_again(self):
    self.assertIsNone(self.make().tick(100.,30.))
    self.assertIsNone(self.make(passes=20).tick(100.,30.))

  def test_live_navigation_still_works(self):
    self.assertIsNotNone(self.make().tick(100.,30.,nav_distance=40.))

  def test_unrelated_live_bump_does_not_validate_cached_point(self):
    m=self.make();m.tick(100.,30.,nav_distance=150.)
    self.assertEqual(len(m.records),1)
    self.assertIsNone(m.tick(100.,30.,nav_distance=150.))

  def test_independent_repeated_impact_remains_active(self):
    self.assertIsNone(self.make(passes=1,impact=True).tick(100.,30.))
    self.assertIsNotNone(self.make(passes=2,impact=True,physical=2).tick(100.,30.))

  def test_manual_repeated_slowdown_does_not_confirm_physical_bump(self):
    self.assertIsNone(self.make(passes=2,cap=20).tick(100.,30.))

  def test_adjacent_lane_record_does_not_apply_without_navigation(self):
    self.assertIsNone(self.make(passes=3,impact=True,cross=4.).tick(100.,30.))

  def test_records_preserved_for_future_observation(self):
    m=self.make();before=m.export();m.tick(100.,30.)
    self.assertEqual(m.export(),before)

  def test_live_smooth_bump_progresses_to_40_and_keeps_learned_target(self):
    m=self.make();r=m.records[0]
    for i in range(9):
      m.finish_pass(r,1.,0,100,r['target'],False,True,200.+i*100.,front=dict(sharp=False, smooth=True))
      applied=m.tick(100.,30.,nav_distance=40.)
      self.assertEqual(applied['target'],r['target'])
      self.assertEqual(r['target'],min(40,30+5*((i+1)//2)))

  def test_lower_road_limit_caps_recalled_target_without_erasing_it(self):
    m = self.make(passes=4)
    m.records[0]['target'] = 40
    for limit in (30, 35, 50):
      applied = m.tick(100., 30., nav_distance=40., road_limit=limit)
      self.assertEqual(applied['target'], min(40, limit))
      self.assertEqual(m.records[0]['target'], 40)

  def test_manual_cap_and_rough_pass_still_reduce_target(self):
    m=self.make(cap=20);r=m.records[0];r['target']=20
    for i in range(3):m.finish_pass(r,1.,0,100,20.,False,True,200.+i*100.,front=dict(sharp=False, smooth=True))
    self.assertEqual(r['target'],20.)
    m.finish_pass(r,4.,3,100,20.,False,True,600.)
    self.assertEqual(r['target'],15.)

  def test_missing_sensor_samples_do_not_raise_speed(self):
    m=self.make();r=m.records[0]
    for i in range(6):m.finish_pass(r,0.,0,5,30.,False,True,200.+i*100.)
    self.assertEqual(r['target'],30)

  def test_legacy_target_above_40_is_bounded(self):
    m=self.make();m.records[0]['target']=50.
    restored=BumpMemory(m.export())
    self.assertEqual(restored.records[0]['target'],40.)


class TestBumpTargetRange(unittest.TestCase):
  def test_bump_limit_migrates_only_once(self):
    root = Path(__file__).resolve().parents[3]
    path = root / 'system/manager/manager.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'migrate_bump_learning_limit')

    class Store(dict):
      def get_bool(self, key):
        return self.get(key, False)

      def put(self, key, value, *, block):
        assert block
        self[key] = value

      put_bool = put

    scope = dict(Params=Store)
    exec(compile(ast.Module(body=[fn], type_ignores=[]), str(path), 'exec'), scope)
    key = 'BumpLearningMaxIncreaseKph'
    for old in (None, 0, 5, 10, 15):
      store = Store() if old is None else Store({key: old})
      scope[fn.name](store)
      self.assertEqual(store[key], 15)
      store[key] = 5
      scope[fn.name](store)
      self.assertEqual(store[key], 5)

  def test_impact_brake_and_reload_floor(self):
    m = BumpMemory()
    r = m._record(37., 127., 0., True)
    m.finish_pass(r, 4., 3, 100, 11., True, False, 100., brake_override=True)
    self.assertEqual((r['target'], r['manual_cap']), (15, 15))
    r.update(target=10, manual_cap=10)
    restored = BumpMemory(m.export()).records[0]
    self.assertEqual((restored['target'], restored['manual_cap']), (15, 15))

  def test_smooth_passes_respect_configured_increase_and_absolute_limit(self):
    for increase, expected in ((0, 30), (10, 40), (15, 40)):
      m = BumpMemory()
      m.raise_limit = increase
      r = m._record(37., 127., 0., True)
      for i in range(10):
        m.finish_pass(r, 1., 0, 100, r['target'], False, True, 100.*i, front=dict(sharp=False, smooth=True))
      self.assertEqual(r['target'], expected)
