"""KYD: one successful manager startup grants one source-build skip on AGNOS."""
import os
from pathlib import Path
import subprocess
import sys
import threading

ROOT = Path(__file__).resolve().parents[3]
DATA = Path('/data')


def enabled(data):
  flag = data / 'params/d/PutPrebuiltOn'
  return flag.is_file() and flag.read_bytes().strip() == b'1'


def revision(root):
  def git(*args):
    return subprocess.check_output(['git', *args], cwd=root, timeout=10).strip()

  if git('status', '--porcelain', '--untracked-files=normal', '--ignore-submodules=none'):
    return ''
  return git('rev-parse', '--verify', 'HEAD').decode('ascii') + ':' + os.environ.get('AGNOS_VERSION', '')


def prepare(root, data):
  marker = root / 'prebuilt'
  # Keep packaged releases independent of the KYD source-build option.
  if marker.is_file() and subprocess.check_output(['git', 'ls-files', '--', 'prebuilt'], cwd=root, timeout=10).strip():
    return 'release'
  previous = marker.read_bytes() if marker.is_file() else b''
  marker.unlink(missing_ok=True)
  forced = False
  for name in ('ks', 'kisa_starting'):
    flag = data / name
    if flag.exists():
      forced = True
      flag.unlink()
  if not enabled(data):
    return 'build'
  key = revision(root)
  if not key:
    return 'build'
  ready = not forced and previous == key.encode() and os.access(root / 'openpilot/system/camerad/camerad', os.X_OK)
  return ('reuse:' if ready else 'build:') + key


def confirm(key, root=ROOT, data=DATA):
  try:
    if key and enabled(data) and not (data / 'ks').exists() and revision(root) == key:
      tmp = root / 'prebuilt.tmp'
      tmp.write_bytes(key.encode())
      tmp.replace(root / 'prebuilt')
  except (OSError, subprocess.SubprocessError, UnicodeError) as exc:
    print(f'KYD prebuilt confirmation skipped: {exc}', file=sys.stderr)


def confirm_on_startup(key, device_ready, processes):
  if key and device_ready and any(p.name == 'ui' and p.running for p in processes):
    # Keep Git filesystem scans off the manager loop.
    threading.Thread(target=confirm, args=(key,), daemon=True).start()
    return ''
  return key


if __name__ == '__main__':
  try:
    print(prepare(ROOT, DATA))
  except (OSError, subprocess.SubprocessError, UnicodeError) as exc:
    print(f'KYD prebuilt unavailable, running build: {exc}', file=sys.stderr)
    print('build')
