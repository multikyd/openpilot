"""Private C4-side SFTP configuration and resumable OpenSSH transfers."""
import base64
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import secrets
import shlex
import shutil
import subprocess
import tempfile
import threading
import time

KEY_DIR = Path('/data/params/kisa_sftp')
FIELDS = {'host': 'KisaBookmarkSftpHost', 'port': 'KisaBookmarkSftpPort',
          'user': 'KisaBookmarkSftpUser', 'remote_dir': 'KisaBookmarkSftpRemoteDir',
          'key_name': 'KisaBookmarkSftpKeyName', 'rate_kbps': 'KisaBookmarkSftpRateKbps',
          'auth_mode': 'KisaBookmarkSftpAuthMode'}


class TransferError(Exception):
  pass


def atomic_write(path, data):
  path = Path(path)
  path.parent.mkdir(parents=True, exist_ok=True)
  temporary = path.with_name(path.name+'.'+secrets.token_hex(6)+'.tmp')
  fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
  try:
    with os.fdopen(fd, 'wb') as output:
      output.write(data)
      output.flush()
      os.fsync(output.fileno())
    os.replace(temporary, path)
    try:
      directory = os.open(path.parent, os.O_RDONLY)
      try: os.fsync(directory)
      finally: os.close(directory)
    except OSError:
      pass
  finally:
    temporary.unlink(missing_ok=True)


def text(value):
  return value.decode('utf8') if isinstance(value, bytes) else str(value or '')


def read_config(params):
  config = {field: text(params.get(key)) for field, key in FIELDS.items()}
  for name, default in (('port', 22), ('rate_kbps', 4096)):
    try: config[name] = int(config[name] or default)
    except ValueError: config[name] = default
  config['auth_mode'] = config['auth_mode'] or 'key'
  config['enabled'] = params.get_bool('KisaBookmarkUploadEnabled')
  return config


def validate_config(config, complete=True):
  result = {name: config.get(name, '') for name in FIELDS}
  result['auth_mode'] = result['auth_mode'] or 'key'
  if result['auth_mode'] not in ('key', 'password'):raise TransferError('INVALID_AUTH_MODE')
  for name in ('host', 'user', 'remote_dir', 'key_name'):
    value = result[name]
    if not isinstance(value, str) or len(value) > 512 or any(ord(c) < 32 for c in value):
      raise TransferError('INVALID_'+name.upper())
    if complete and not value and (name != 'key_name' or result['auth_mode'] == 'key'):
      raise TransferError('MISSING_'+name.upper())
  if result['host'] and not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.:-]*', result['host']):
    raise TransferError('INVALID_HOST')
  if result['user'] and not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]*', result['user']):
    raise TransferError('INVALID_USER')
  directory = result['remote_dir']
  if directory and (not directory.startswith('/') or '..' in PurePosixPath(directory).parts or
                    any(c in directory for c in '*?[]\\')):
    raise TransferError('INVALID_REMOTE_DIR')
  if result['key_name'] and (Path(result['key_name']).name != result['key_name'] or
                            not re.fullmatch(r'[A-Za-z0-9_. -]+', result['key_name']) or
                            result['key_name'].startswith('.')):
    raise TransferError('INVALID_KEY_NAME')
  for name, default, low, high in (('port', 22, 1, 65535), ('rate_kbps', 4096, 64, 65536)):
    if isinstance(result[name], (bool, float)):raise TransferError('INVALID_'+name.upper())
    try: result[name] = int(result[name] or default)
    except (TypeError, ValueError): raise TransferError('INVALID_'+name.upper()) from None
    if not low <= result[name] <= high: raise TransferError('INVALID_'+name.upper())
  if type(config.get('enabled',False)) is not bool:raise TransferError('INVALID_ENABLED')
  result['enabled'] = config.get('enabled',False)
  return result


def save_target(params):
  # Preserve an already configured server uploader across the initial migration.
  if params.get_bool('KisaBookmarkUploadEnabled'):
    return 'server'
  value=text(params.get('KisaBookmarkSaveTarget'))
  return value if value in ('phone','server') else 'phone'


def destination_id(config):
  return hashlib.sha256(json.dumps([config[k] for k in ('host', 'port', 'user', 'remote_dir')]).encode()).hexdigest()[:20]


def quote(value):
  if any(ord(c) < 32 for c in value): raise TransferError('INVALID_PATH')
  return '"'+value.replace('\\', '\\\\').replace('"', '\\"')+'"'


def error_code(stderr, fallback):
  # Expose fixed codes only. OpenSSH diagnostics can include private paths.
  value = stderr.lower()
  if 'subsystem request failed' in value or 'subsystem not found' in value: return 'SFTP_SUBSYSTEM'
  if 'no matching ' in value or 'unable to negotiate' in value: return 'SSH_NEGOTIATION'
  if 'host key' in value or 'host identification' in value: return 'HOST_KEY'
  if 'permission denied' in value or 'load key' in value or 'invalid format' in value: return 'AUTH_OR_PERMISSION'
  if 'no space left' in value or 'quota exceeded' in value: return 'SFTP_SPACE_OR_QUOTA'
  if 'timed out' in value or 'connection' in value or 'resolve hostname' in value: return 'NETWORK'
  if re.search(r'(?m)^(?:remote rename|couldn.t rename|rename .+:)', value): return 'SFTP_RENAME_FAILED'
  return fallback


def password_path(config, directory=KEY_DIR):
  identity = hashlib.sha256(json.dumps([config[k] for k in ('host','port','user')]).encode()).hexdigest()[:24]
  return Path(directory)/('password-'+identity)


ASKPASS = """#!/usr/bin/env python3
import os
from pathlib import Path
path = Path(os.environ['KISA_SFTP_PASSWORD_FILE'])
if path.is_symlink():raise SystemExit(1)
print(path.read_text(encoding='utf8'), end='')
"""


class SftpClient:
  def __init__(self, config, key_dir=KEY_DIR, cancel=None, run=None):
    self.config = validate_config(config)
    self.key_dir = Path(key_dir)
    self.cancel = cancel or threading.Event()
    self.runner = run
    self.server_hash = bool(shutil.which('ssh'))

  def command(self, *, checksum_path=None):
    c = self.config
    hosts = self.key_dir/'known_hosts'
    if not hosts.is_file() or hosts.is_symlink(): raise TransferError('HOST_KEY_REQUIRED')
    binary = shutil.which('sftp' if checksum_path is None else 'ssh')
    if not binary: raise TransferError('SFTP_CLIENT_MISSING')
    host = '['+c['host']+']' if ':' in c['host'] else c['host']
    command = [binary, '-F', os.devnull, '-oBatchMode='+('no' if c['auth_mode']=='password' else 'yes')]
    if checksum_path is None:
      command += ['-b', '-', '-f', '-P', str(c['port']), '-l', str(c['rate_kbps'])]
    else:
      host = c['host']
      command += ['-T', '-p', str(c['port'])]
    command += ['-oStrictHostKeyChecking=yes', '-oUserKnownHostsFile='+str(hosts),
                '-oConnectTimeout=12', '-oServerAliveInterval=10', '-oServerAliveCountMax=3']
    if c['auth_mode'] == 'key':
      key = self.key_dir/c['key_name']
      if not key.is_file() or key.is_symlink():raise TransferError('KEY_MISSING')
      command += ['-i', str(key), '-oBatchMode=yes', '-oIdentitiesOnly=yes',
                  '-oPasswordAuthentication=no', '-oKbdInteractiveAuthentication=no']
    else:
      password = password_path(c, self.key_dir)
      if not password.is_file() or password.is_symlink():raise TransferError('PASSWORD_REQUIRED')
      command += ['-oBatchMode=no', '-oNumberOfPasswordPrompts=1', '-oPubkeyAuthentication=no',
                  '-oPreferredAuthentications=password', '-oPasswordAuthentication=yes',
                  '-oKbdInteractiveAuthentication=no']
    command += [c['user']+'@'+host]
    if checksum_path is not None:
      command.append('sha256sum < '+shlex.quote(checksum_path))
    nice = shutil.which('nice') if os.name != 'nt' else None
    return ([nice, '-n', '15'] if nice else [])+command

  def batch(self, commands, timeout=1800):
    payload='\n'.join(commands+['bye'])+'\n'
    return self._run(self.command(), payload, timeout)

  def _run(self, command, payload, timeout):
    if self.runner:
      return self.runner(command, payload, timeout)
    env=dict(os.environ, LC_ALL='C')
    if self.config['auth_mode'] == 'password':
      helper = self.key_dir/'transport.askpass'
      atomic_write(helper, ASKPASS.encode('utf8'))
      os.chmod(helper, 0o700)
      env.update(SSH_ASKPASS=str(helper), SSH_ASKPASS_REQUIRE='force', DISPLAY='kisa:0',
                 KISA_SFTP_PASSWORD_FILE=str(password_path(self.config, self.key_dir)))
    process=subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                             stderr=subprocess.PIPE, text=True, encoding='utf8', errors='replace', env=env)
    start=time.monotonic()
    try:
      data=payload
      while True:
        if self.cancel.is_set(): raise TransferError('CANCELLED')
        if time.monotonic()-start > timeout: raise TransferError('TIMEOUT')
        try:
          out, err=process.communicate(data, timeout=1)
          return process.returncode, out[-65536:], err[-65536:]
        except subprocess.TimeoutExpired:
          data=None
    finally:
      if process.poll() is None:
        process.kill()
        process.communicate()

  def stat(self, path):
    code, out, err=self.batch(['@ls -ln '+quote(path)], 30)
    if code:
      status = error_code(err, 'SFTP_STAT_FAILED')
      if status == 'SFTP_STAT_FAILED' and ('no such file' in err.lower() or 'not found' in err.lower()):
        return None
      raise TransferError(status)
    for line in out.splitlines():
      fields=line.split()
      if len(fields)>=5 and fields[0].startswith('-') and fields[4].isdigit(): return int(fields[4])
    raise TransferError('REMOTE_NOT_FILE')

  def final_path(self, sha256, remote_name=None):
    if not re.fullmatch(r'[0-9a-f]{64}',sha256):raise TransferError('INVALID_ARCHIVE_ID')
    if remote_name is None:
      remote_name='bookmark-'+sha256+'.zip'
    elif not isinstance(remote_name, str) or not re.fullmatch(
        r'\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}\.\d{6}(?:-\d+)?\.zip', remote_name, re.ASCII):
      raise TransferError('INVALID_ARCHIVE_NAME')
    return self.config['remote_dir'].rstrip('/')+'/'+remote_name

  def matches(self, path, sha256, size):
    # KYD: prefer the server digest to avoid downloading video over mobile data.
    if self.stat(path) != size:
      return False
    if self.server_hash:
      code, out, err = self._run(self.command(checksum_path=path), '', 60)
      match = re.fullmatch(r'([0-9a-f]{64})[ \t]+-', out.strip())
      if code == 0 and match:
        return match[1] == sha256
      if code and error_code(err, '') in ('HOST_KEY', 'NETWORK'):
        raise TransferError(error_code(err, 'SFTP_VERIFY_FAILED'))
      # Restricted SFTP accounts may not permit a shell or have sha256sum installed.
      self.server_hash = False
    return self._readback(path, sha256, size)

  def _readback(self, path, sha256, size):
    with tempfile.TemporaryDirectory(prefix='bookmark-check-') as directory:
      if shutil.disk_usage(directory).free < size + 32*1024*1024:
        raise TransferError('LOCAL_SPACE')
      copy = Path(directory)/'remote.zip'
      code, _, err = self.batch(['@get '+quote(path)+' '+quote(copy.as_posix())])
      if code:
        raise TransferError(error_code(err, 'SFTP_VERIFY_FAILED'))
      digest = hashlib.sha256()
      with copy.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
          if self.cancel.is_set():
            raise TransferError('CANCELLED')
          digest.update(block)
      return digest.hexdigest() == sha256

  def is_complete(self, sha256, remote_name, size):
    return self.matches(self.final_path(sha256, remote_name), sha256, size)

  def upload(self, local, sha256, remote_name=None):
    local = Path(local)
    size = local.stat().st_size
    final = self.final_path(sha256, remote_name)
    part = final+'.part'
    if self.matches(final, sha256, size):
      return 'already_done'

    # KYD: a short partial may belong to an interrupted or damaged transfer.
    # Allow one resume attempt. A bad prefix must never survive a full retry.
    partial = self.stat(part)
    resume = partial is not None and 0 < partial < size
    for attempt in range(2):
      if self.cancel.is_set():
        raise TransferError('CANCELLED')
      transfer = '@reput' if resume and not attempt else '@put'
      code, _, err = self.batch(self.prepare_directory()+[transfer+' '+quote(local.as_posix())+' '+quote(part)])
      if code:
        reason = error_code(err, 'SFTP_UPLOAD_FAILED')
        if transfer == '@reput' and reason == 'SFTP_UPLOAD_FAILED':
          continue
        raise TransferError(reason)
      if self.matches(part, sha256, size):
        break
    else:
      raise TransferError('REMOTE_HASH_MISMATCH')

    # Keep any displaced file for recovery, including a name collision from another device.
    commands = []
    if self.stat(final) is not None:
      backup = final+'.unverified-'+secrets.token_hex(8)
      commands.append('@rename '+quote(final)+' '+quote(backup))
    commands.append('@rename '+quote(part)+' '+quote(final))
    code, _, err = self.batch(commands)
    if code:
      raise TransferError(error_code(err, 'SFTP_RENAME_FAILED'))
    if not self.matches(final, sha256, size):
      raise TransferError('REMOTE_HASH_MISMATCH')
    return 'saved'

  def prepare_directory(self):
    parts = PurePosixPath(self.config['remote_dir']).parts[1:]
    return ['-@mkdir '+quote('/'+'/'.join(parts[:i])) for i in range(1,len(parts)+1)]

  def test_connection(self):
    # Actually test write permission without writing log/video data.
    probe=self.config['remote_dir'].rstrip('/')+'/.kisa-test-'+secrets.token_hex(8)
    fd, name=tempfile.mkstemp()
    try:
      with os.fdopen(fd,'wb') as f: f.write(b'kisa-sftp-test\n')
      code, _, err=self.batch(self.prepare_directory()+['@cd '+quote(self.config['remote_dir']),
                              '@put '+quote(Path(name).as_posix())+' '+quote(probe), '@rm '+quote(probe)], 30)
      if code: raise TransferError(error_code(err, 'SFTP_CONNECTION_TEST_FAILED'))
    finally:
      Path(name).unlink(missing_ok=True)
