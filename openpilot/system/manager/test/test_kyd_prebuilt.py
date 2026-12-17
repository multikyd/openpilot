import os
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from openpilot.system.manager import kyd_prebuilt as pb


class TestPrebuilt(unittest.TestCase):
  def git(self, *args):
    subprocess.run(['git', '-c', 'user.name=Test', '-c', 'user.email=test@example.org', *args],
                   cwd=self.root, check=True, capture_output=True)

  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.data = Path(tmp.name)
    self.root = self.data / 'openpilot'
    self.marker = self.root / 'prebuilt'
    self.flag = self.data / 'params/d/PutPrebuiltOn'
    self.flag.parent.mkdir(parents=True)
    self.flag.write_text('1')
    self.binary = self.root / 'openpilot/system/camerad/camerad'
    self.binary.parent.mkdir(parents=True)
    self.binary.touch(mode=0o755)
    self.code = self.root / 'source.py'
    self.code.write_text('x = 1')
    (self.root / '.gitignore').write_text('/openpilot/system/camerad/camerad\n')
    self.git('init')
    self.git('add', '.')
    self.git('commit', '-m', 'base')

  def plan(self):
    return pb.prepare(self.root, self.data)

  def success(self):
    action, key = self.plan().split(':', 1)
    pb.confirm(key, self.root, self.data)
    self.assertTrue(self.marker.exists())
    return action

  def test_repeat_and_failed_start(self):
    self.assertEqual([self.success() for _ in range(3)], ['build', 'reuse', 'reuse'])
    self.assertTrue(self.plan().startswith('reuse:'))
    self.assertFalse(self.marker.exists())
    self.assertEqual(self.success(), 'build')

  def test_off_update_and_legacy(self):
    self.success()
    for name in ('ks', 'kisa_starting'):
      (self.data / name).touch()
      self.assertEqual(self.success(), 'build')
      self.assertFalse((self.data / name).exists())
    self.flag.write_text('0')
    self.assertEqual(self.plan(), 'build')
    self.assertFalse(self.marker.exists())
    self.flag.unlink()
    self.assertEqual(self.plan(), 'build')

  def test_changes(self):
    self.success()
    self.code.write_text('x = 2')
    self.assertEqual(self.plan(), 'build')
    self.git('commit', '-am', 'change')
    self.success()
    self.git('commit', '--allow-empty', '-m', 'new head')
    self.assertEqual(self.success(), 'build')
    self.binary.unlink()
    self.assertTrue(self.plan().startswith('build:'))

  def test_change_during_startup(self):
    key = self.plan().split(':', 1)[1]
    (self.root / 'extra.py').touch()
    pb.confirm(key, self.root, self.data)
    self.assertFalse(self.marker.exists())
    self.assertEqual(self.plan(), 'build')

  def test_release(self):
    self.marker.touch()
    self.git('add', '-f', 'prebuilt')
    self.git('commit', '-m', 'release')
    self.assertEqual(self.plan(), 'release')
    self.assertTrue(self.marker.exists())

  def test_ready_gate(self):
    ui = SimpleNamespace(name='ui', running=True)
    with patch.object(pb.threading, 'Thread') as worker:
      self.assertEqual(pb.confirm_on_startup('key', False, [ui]), 'key')
      self.assertEqual(pb.confirm_on_startup('key', True, []), 'key')
      worker.assert_not_called()
      self.assertEqual(pb.confirm_on_startup('key', True, [ui]), '')
      worker.return_value.start.assert_called_once()

  def test_launcher_build_failure(self):
    script = (pb.ROOT / 'launch_chffrplus.sh').read_text()
    block = script[script.index('  unset KYD_BOOT_KEY'):script.index('  # Hand the early logging agent')]
    block = block.replace('[ -f /AGNOS ]', 'true').replace('python3 ./kyd_prebuilt.py', 'echo "$PLAN"')
    launcher = 'function launch {\n' + block + '\n echo "manager:$KYD_BOOT_KEY"\n}\nlaunch'
    build = self.root / 'build.py'
    build.write_text('#!/bin/sh\necho build\nexit "$RESULT"\n')
    build.chmod(0o755)
    for plan, status, expected in [('build:key', 1, 'build'), ('build:key', 0, 'build\nmanager:key'),
                                   ('reuse:key', 1, 'manager:key'), ('build', 0, 'build\nmanager:')]:
      result = subprocess.run(['bash', '-c', launcher], cwd=self.root, capture_output=True, text=True,
                              env={**os.environ, 'PLAN': plan, 'RESULT': str(status)})
      self.assertEqual(result.stdout.strip(), expected)
      self.assertEqual(result.returncode, int(expected == 'build'))
