"""One local, send-only UI preview. No camera stream, microphone or control bridge."""
import asyncio
import json
import logging
import mmap
import os
from pathlib import Path
import selectors
import struct
import subprocess
import sys
import tempfile
import threading
import time

from openpilot.selfdrive.kisapilot.drive_monitor import SIZE, Preview

ENCODER = Path(__file__).resolve().parents[2] / 'system/loggerd/monitor_encoder'
_WORKER = [sys.executable, '-m', 'openpilot.selfdrive.kisapilot.monitor_rtc']


def local_offer(body, peer):
  if not isinstance(body, dict) or not isinstance(body.get('sdp'), str):
    raise ValueError
  lines = body['sdp'].splitlines()
  media = [line.split()[0] for line in lines if line.startswith('m=')]
  if sorted(media) != ['m=application', 'm=video'] or 'a=recvonly' not in lines:
    raise ValueError

  # Browser mDNS candidates are unnecessary: ICE can learn the peer on its first check.
  def allowed(line):
    if not line.startswith('a=candidate:'):
      return True
    parts = line.split()
    return len(parts) >= 8 and parts[2].lower() == 'udp' and parts[4] == peer and parts[7] == 'host'
  return '\r\n'.join(line for line in lines if allowed(line)) + '\r\n'


class ScreenTrack:
  id = 'screen'
  kind = 'video'
  _dt = .05

  def __init__(self, preview, start):
    self.preview, self.start = preview, start
    self.last = self.low_until = 0.
    self.key = False
    self.report = None
    self.process = self.screen = self.shared = None

  def allocate(self):
    size = SIZE[0]*SIZE[1]*4
    self.shared = tempfile.TemporaryFile(dir='/dev/shm')
    self.shared.truncate(size)
    self.screen = mmap.mmap(self.shared.fileno(), size)

  async def open(self):
    fd = self.shared.fileno()
    self.process = await asyncio.create_subprocess_exec(str(ENCODER), str(fd), pass_fds=(fd,),
                                                        stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE)

  def request_keyframe(self):
    self.key = True

  def command(self):
    report = self.stream.get_receiver_report_stats().get('road')
    if report and report.highest_seq_no != self.report:
      self.report = report.highest_seq_no
      if report.fraction_lost >= 5:  # ~2% loss
        self.low_until = time.monotonic() + 5.
    command = int(self.key) | (2 if time.monotonic() < self.low_until else 0)
    self.key = False
    return bytes([command])

  async def recv(self):
    if self.screen is None:
      self.allocate()
    channel = self.stream.get_messaging_channel()
    while True:
      item = await asyncio.to_thread(self.preview.get, self.last, screen=self.screen)
      if item:
        break
      # DeX can start before the onroad UI. Leave the hardware free while waiting.
      if not self.last and channel.is_open():
        channel.send('waiting')
      await asyncio.sleep(.015)
    if self.process is None:
      await self.open()
    self.last, info = item
    self.process.stdin.write(self.command())
    async with asyncio.timeout(1.):
      n, = struct.unpack('<I', await self.process.stdout.readexactly(4))
      if not 0 < n <= 1048576:
        raise ValueError('Invalid screen packet')
      data = await self.process.stdout.readexactly(n)
    pts = round((self.last-self.start)*90000)
    if channel.is_open():
      info.update(rtp=(self.offset+pts) & 0xffffffff, elapsed=(self.last-self.start)*1000,
                  w=SIZE[0], h=SIZE[1])
      channel.send(json.dumps(info, allow_nan=False))
    return Packet(data, pts)

  async def close(self):
    if self.process:
      self.process.stdin.close()
      try:
        await asyncio.wait_for(self.process.wait(), .5)
      except TimeoutError:
        self.process.kill()
        await self.process.wait()
    if self.screen:
      self.screen.close()
    if self.shared:
      self.shared.close()


class Packet(bytes):
  def __new__(cls, data, pts):
    packet = super().__new__(cls, data)
    packet.pts = pts
    return packet


async def serve(offer, local, preview, start):
  from teleoprtc.stream import WebRTCAnswerStream, RTCSessionDescription
  from teleoprtc.tracks import TiciTrackWrapper

  screen = ScreenTrack(preview, start)

  class MonitorTrack(TiciTrackWrapper):
    def request_keyframe(self):
      screen.request_keyframe()

  track = MonitorTrack('road', screen)
  stream = WebRTCAnswerStream(RTCSessionDescription(sdp=offer, type='offer'), consumed_camera_types=[],
                              consume_audio=False, video_producer_tracks=[track], audio_producer_tracks=[],
                              should_add_data_channel=False, bind_address=local, local_only=True)
  screen.stream = stream
  try:
    desc = await asyncio.wait_for(stream.start(), 3.)
    # Match the exact RTP timestamp used by teleoprtc; predictions must never cross frames.
    screen.offset = stream._track_state[0][2].start_timestamp
    print(json.dumps({'type': desc.type, 'sdp': desc.sdp}), flush=True)
    await asyncio.wait_for(stream.wait_for_connection(), 6.)
    # Stop even if a disappearing hotspot never delivers a disconnect.
    alive = time.monotonic()

    def heartbeat(message):
      nonlocal alive
      if message == 'view':
        alive = time.monotonic()

    stream.set_message_handler(heartbeat)
    while time.monotonic() - alive < 2.:
      try:
        await asyncio.wait_for(stream.wait_for_disconnection(), .5)
        break
      except TimeoutError:
        pass
  finally:
    try:
      await stream.stop()
    finally:
      # A cancelled to_thread() can still be copying the last frame into the mapping.
      await asyncio.get_running_loop().shutdown_default_executor()
      await screen.close()


def answer(body, local, peer, preview):
  try:
    offer = local_offer(body, peer)
  except ValueError:
    return '', 400
  if not os.access(ENCODER, os.X_OK):
    return '', 503
  # Keep native WebRTC lifetime and failure isolated from the agent. Reserve
  # the sole UI capture slot until the worker exits, including during teardown.
  if not preview.lock.acquire(False):
    return '', 409
  proc = None
  try:
    payload = json.dumps([offer, local, time.monotonic()]).encode()
    proc = subprocess.Popen(_WORKER, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    proc.stdin.write(payload)
    proc.stdin.close()
    with selectors.DefaultSelector() as ready:
      ready.register(proc.stdout, selectors.EVENT_READ)
      if ready.select(4.):
        reply = json.loads(proc.stdout.readline(131072))
        if reply.get('type') == 'answer':
          return reply, 200, {'Cache-Control': 'no-store'}
      proc.kill()
  except (ValueError, OSError):
    logging.exception('Monitor RTC unavailable')
    if proc is not None:
      proc.kill()
  finally:
    if proc is None:
      preview.lock.release()
    else:
      def reap():
        try:
          proc.wait()
          proc.stdout.close()
        finally:
          preview.lock.release()

      threading.Thread(target=reap, daemon=True).start()
  return '', 503


if __name__ == '__main__':
  sdp, address, started = json.load(sys.stdin)
  asyncio.run(serve(sdp, address, Preview(), started))
