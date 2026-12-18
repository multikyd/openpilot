import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from openpilot.selfdrive.kisapilot import bump_replay_import as replay
from openpilot.selfdrive.kisapilot.bump_learning import BumpMemory, MAX_RECORDS, offset


def observation(heading=0., sharp=True):
  return dict(lat=37., lon=127., heading=heading, peak=4. if sharp else 1.,
              replayed_kph=23 if sharp else 30, front=dict(speed=32., sharp=sharp))


class TestBumpReplayImport(unittest.TestCase):
  def test_match_map_anchor_preserve_lower_target_and_direction(self):
    m = BumpMemory()
    old = m._record(*offset(37., 127., 0., 18.), 359., True)
    old.update(map_lat=37., map_lon=127., passes=5, target=17, manual_cap=19, last_peak=5.,
               override_passes=[dict(speed=39)], smooth=1)
    reverse = m._record(37., 127., 180., True)
    other = m._record(38., 127., 0., True)
    result, skipped = replay.merge_observations(m.export(), [observation()]*2, 30)
    self.assertEqual(skipped, 0)
    one, two, three = result['records']
    self.assertEqual((one['target'], one['manual_cap'], one['passes'], one['lat'], one['last_peak']),
                     (17, 19, 5, old['lat'], 5.))
    self.assertNotIn('override_passes', one)
    self.assertEqual((two, three), (reverse, other))
    self.assertEqual(old['smooth'], 1)

  def test_independent_directions_and_retry_after_reload(self):
    rows = [observation(), observation(180., False)]
    first, _ = replay.merge_observations(dict(version=1, records=[]), rows, 30)
    self.assertEqual([r['target'] for r in first['records']], [23, 30])
    restored = BumpMemory(first)
    self.assertEqual(replay.merge_observations(restored.export(), rows, 30)[0], first)
    self.assertLess(restored.records[0]['physical_passes'], 2)
    restored.records[1]['target'] = 35
    self.assertEqual(replay.merge_observations(restored.export(), rows, 30)[0]['records'][1]['target'], 35)

  def test_full_memory_does_not_evict(self):
    m = BumpMemory()
    for i in range(MAX_RECORDS):
      m._record(37.+i*.001, 127., 0., True)
    merged, skipped = replay.merge_observations(m.export(), [observation(180.), observation()], 30)
    self.assertEqual(skipped, 1)
    self.assertEqual(merged['records'][0]['target'], 23)
    self.assertEqual(merged['records'][1:], m.records[1:])

  def test_empty_corrupt_and_interrupted_import(self):
    with tempfile.TemporaryDirectory() as folder:
      file = Path(folder)/replay.MEMORY

      class Store:
        marked = False
        writes = 0

        def get_param_path(self, key):
          return str(file)

        def get_bool(self, key):
          return self.marked

        def put_bool(self, key, value, block):
          self.marked = value

        def put(self, key, data, block):
          self.writes += 1
          file.write_text(json.dumps(data))
          raise OSError("interrupted before marker")

        def get(self, key, **kwargs):
          return 30 if key == 'BumpTargetKph' else json.loads(file.read_bytes())

      store = Store()
      self.assertIsNone(replay.import_once(store, "unrelated", "device"))
      with patch.object(replay, 'load_observations', return_value=[observation()]):
        for bad in ('{', '{"version":2,"records":[]}', '{"version":1,"records":[{}]}'):
          file.write_text(bad)
          with self.assertRaises(ValueError):
            replay.import_once(store, "id", "serial")
          self.assertEqual(file.read_text(), bad)
        file.unlink()
        with self.assertRaises(OSError):
          replay.import_once(store, "id", "serial")
        self.assertFalse(store.marked)
        self.assertEqual(replay.import_once(store, "id", "serial"), 0)
        self.assertTrue(store.marked)
        self.assertIsNone(replay.import_once(store, "id", "serial"))
        self.assertEqual(store.writes, 1)
