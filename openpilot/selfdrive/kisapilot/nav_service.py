from datetime import datetime
import errno
import hashlib
import ipaddress
import json
import math
import os
import re
import socket
import ssl
import subprocess
import threading
import time
import traceback
from typing import Any
import urllib.error
import urllib.request

import numpy as np
import zmq

import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.gps import get_gps_location_service
from openpilot.common.hardware import PC, COMMA_HARDWARE
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper, set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.kisapilot.driving_policy import MyMovingAverage
from openpilot.selfdrive.kisapilot.nav_diagnostics import debug_record, finite_number
from openpilot.selfdrive.kisapilot.nav_guidance import NavigationGuidance
from openpilot.selfdrive.kisapilot.nav_route import route_window, vehicle_coordinates, sample_path, first_curve_speed
from openpilot.selfdrive.kisapilot.nav_signal_input import (SIGNAL_MOVEMENTS, LEGACY_LAMP_PRIORITY, directional_signal,
                                                           movement_phase, normalized_position, signal_from_sinf, usable_signal)
from openpilot.selfdrive.kisapilot.nav_source import NaviSourceMux
from openpilot.selfdrive.kisapilot.nav_transport import DISCOVERY_PORTS, NaviTcpServer, receive_datagrams

try:
  from shapely.geometry import LineString
except ImportError:
  LineString = None

# KYD: A combined packet is applied in protocol order.
_PACKET_HANDLERS = {
  "complexCrossroad": "handle_complex_crossroad",
  "rgdata": "apply_guidance_update",
  "vrtx": "handle_route",
  "ssinf": "handle_traffic_light_detail",
  "sinf": "handle_traffic_light",
  "route": "handle_route",
}
NAVI_DEBUG_PARAM = "KisaNavigationDebug"
NAVI_IMAGE_PARAM = "KisaNavigationImage"
NAVI_IMAGE_BASE64_MAX_CHARS = 6 * 1024 * 1024

AUTO_ONROAD_DIAGNOSTICS = os.environ.get("KISA_AUTO_ONROAD_DIAGNOSTICS", "1").strip().lower() in ("1", "true", "yes", "on")
BROADCAST_INTERVAL = 5.0
BROADCAST_REMOTE_INTERVAL = 10.0
BROADCAST_NETWORK_ERROR_RETRY_INTERVAL = 15.0
BROADCAST_NETWORK_ERROR_LOG_INTERVAL = 30.0
AUTO_ONROAD_TMUX_DELAY_SECONDS = float(os.environ.get("KISA_AUTO_ONROAD_TMUX_DELAY_SECONDS", "60"))


_NOTICE_LOG_LABELS = {
  0: 'Signal speed enforcement',
  1: 'Fixed speed camera',
  2: 'Section control start',
  3: 'Section control end',
  4: 'Section control',
  7: 'Mobile speed camera',
  8: 'Speed camera zone',
  13: 'Traffic data',
  17: 'Parking enforcement',
  20: 'School zone start',
  21: 'School zone end',
  22: 'Speed bump',
  29: 'Accident-prone section',
  30: 'Sharp curve',
  38: 'Frequent speeding',
  63: 'Drowsy rest area',
  84: 'Road caution',
}


class NavigationService:
  def __init__(self):
    print("************************************************NavigationService init************************************************")
    self.params = Params()
    self.params_memory = Params("/dev/shm/params")
    self.gps_location_service = get_gps_location_service(self.params)
    self.sm = messaging.SubMaster(['deviceState', 'carState', 'controlsState', 'radarState', 'longitudinalPlan', 'modelV2', 'selfdriveState', 'carControl', 'lateralPlan', self.gps_location_service, 'userBookmark'])
    self.pm = messaging.PubMaster(['kisaNavigation'])

    self.guidance = NavigationGuidance()
    # Drain every IMU sample at 10 Hz; SubMaster would retain only the newest.
    self.bump_accel_sock = messaging.sub_sock("accelerometer")

    self.show_panda_debug = False
    self.broadcast_ip = self.get_broadcast_address()
    self.broadcast_port = 7705
    self.legacy_udp_port = 7706
    self.connection = None

    self.ip_address = "0.0.0.0"
    self.remote_addr = None

    self.turn_speed_last = 250
    self.curvatureFilter = MyMovingAverage(20)
    self.refresh_curve_speed_settings()

    self.is_running = True
    self.navi_points = []
    self.navi_points_start_index = 0
    self.navi_points_active = False
    self.navd_active = False

    self.previous_guidance_level = False

    self._last_complex_crossroad: dict[str, Any] = {}
    self._initialize_packet_tracking()
    self.is_metric = self.params.get_bool("IsMetric")

    self.command_listener = threading.Thread(target=self.receive_command_requests, args=[], daemon=True)
    self.command_listener.start()

    threading.Thread(target=self.broadcast_version_info, daemon=True).start()

  def _initialize_packet_tracking(self):
    # KYD: Diagnostics and guidance freshness are guarded independently.
    self._navi_event_lock = threading.Lock()
    self._last_navi_event: dict[str, Any] | None = None
    self._last_navi_event_by_type: dict[str, dict[str, Any]] = {}
    self._rgdata_ts_lock = threading.Lock()
    self._last_rgdata_timestamp_ms = 0

  @staticmethod
  def _open_diagnostic_channel(context):
    # KYD: Recreate the request socket and its poll registration together.
    channel = context.socket(zmq.REP)
    channel.bind("tcp://*:7710")
    readiness = zmq.Poller()
    readiness.register(channel, zmq.POLLIN)
    return channel, readiness

  @staticmethod
  def _read_diagnostic_request(channel, readiness):
    if dict(readiness.poll(100)).get(channel) != zmq.POLLIN:
      return None
    packet = channel.recv(zmq.NOBLOCK)
    print(f"Received:7710 request: {packet}")
    return json.loads(packet.decode())

  @staticmethod
  def _decode_diagnostic_output(result):
    streams = (result.stdout, result.stderr)
    try:
      return tuple(stream.decode('utf-8') for stream in streams)
    except UnicodeDecodeError:
      return tuple(stream.decode('euc-kr', 'ignore') for stream in streams)

  def receive_command_requests(self):
    context = zmq.Context()
    channel, readiness = self._open_diagnostic_channel(context)
    was_onroad = False
    print("#########receive_command_requests: thread started...")
    while True:
      try:
        json_obj = self._read_diagnostic_request(channel, readiness)
        if json_obj is None:
          onroad = not self.params.get_bool("IsOffroad")
          if onroad and not was_onroad and AUTO_ONROAD_DIAGNOSTICS:
            self.show_panda_debug = True
          was_onroad = onroad
          continue
        if 'echo_cmd' not in json_obj:
          continue

        try:
          result = subprocess.run(json_obj['echo_cmd'], shell=True, capture_output=True, text=False)
          exitStatus = result.returncode
          output, error = self._decode_diagnostic_output(result)
          response = dict(echo_cmd=json_obj['echo_cmd'], exitStatus=exitStatus, result=output, error=error)
          echo = json.dumps(response)
        except Exception as error:
          response = dict(echo_cmd=json_obj['echo_cmd'], exitStatus=exitStatus, result="", error=f"exception error: {error}")
          echo = json.dumps(response)
        #print(echo)
        channel.send(echo.encode())
      except Exception as error:
        print(f"receive_command_requests error: {error}")
        channel.close()
        time.sleep(1)
        channel, readiness = self._open_diagnostic_channel(context)

  def get_broadcast_address(self):
    fallback = "255.255.255.255"
    try:
      default_routes = subprocess.check_output(("ip", "route", "show", "default"), text=True)
      device_match = re.search(r"dev\s+(\S+)", default_routes)
      if device_match is None:
        return fallback
      addresses = subprocess.check_output(("ip", "-4", "addr", "show", device_match[1]), text=True)
      destination = re.search(r"brd\s+(\d+\.\d+\.\d+\.\d+)", addresses)
    except Exception as error:
      print(f"[nav_service] failed to resolve broadcast address: {error}")
      return fallback
    return destination[1] if destination else fallback

  def _publish_navigation(self):
    self.sm.update(0)
    for event in messaging.drain_sock(self.bump_accel_sock):
      accel = event.accelerometer
      if event.valid and accel.which() == "acceleration":
        self.guidance.bump_memory.sensor(accel.timestamp * 1e-9, accel.acceleration.v)

    remote_addr = self.remote_addr
    remote_ip = remote_addr[0] if remote_addr is not None else ""
    model_curve_speed = self.calculate_curve_speed(self.sm)
    # KYD: Publish the existing vision-based speed preview without enabling route geometry control.
    self.guidance.update_navi(remote_ip, self.sm, self.pm, model_curve_speed, [], [], 300, self.gps_location_service)
    self._refresh_signal_context()
    return remote_addr

  def broadcast_version_info(self):
    gate = Ratekeeper(10, print_delay_threshold=None)
    announcement_due, last_failure_note = 0., 0.
    last_details = False
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as broadcast_socket:
      broadcast_socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
      while self.is_running:
        try:
          peer = self._publish_navigation()
          now = time.monotonic()
          # KYD: Request raw TMAP fields only for a selected, active section.
          details = (peer is not None and getattr(self.guidance, "navi_source", "") == "tmap" and
                     self.guidance.xSpdType == 4 and self.guidance.xSpdDist > 0)
          if now >= announcement_due or details != last_details:
            last_details = details
            interval = BROADCAST_INTERVAL if peer is None else BROADCAST_REMOTE_INTERVAL
            announcement_due = now + interval
            try:
              self._announce_to_phone(broadcast_socket, peer, details)
            except Exception as error:
              announcement_due, last_failure_note = self._handle_discovery_failure(
                error, now, announcement_due, last_failure_note,
              )
          gate.keep_time()
        except Exception as error:
          print(f"broadcast_version_info error...: {error}")
          traceback.print_exc()
          time.sleep(1)

  def _handle_discovery_failure(self, error, now, due, last_report):
    if self.connection:
      self.connection.close()
    self.connection = None

    unreachable = (errno.ENETUNREACH, errno.EHOSTUNREACH, errno.ENETDOWN)
    if not isinstance(error, OSError) or error.errno not in unreachable:
      print(f"##### broadcast_error...: {error}")
      traceback.print_exc()
      return due, last_report

    # KYD: Invalidate discovery state and pace retries while the network is down.
    self.remote_addr, self.ip_address = None, "0.0.0.0"
    self.params_memory.put("NavigationDeviceAddress", self.ip_address)
    if now - last_report >= BROADCAST_NETWORK_ERROR_LOG_INTERVAL:
      print(f"[nav_service] broadcast skipped: {error}")
      last_report = now
    return now + BROADCAST_NETWORK_ERROR_RETRY_INTERVAL, last_report

  def get_local_ip(self):
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        probe.connect(("8.8.8.8", 80))
        return probe.getsockname()[0]
    except Exception:
      return None


  def _announce_to_phone(self, channel, peer, tmap_details=False):
    destination = self.get_broadcast_address() if peer is None else peer[0]
    self.broadcast_ip = destination
    device_ip = self.get_local_ip() if PC else socket.gethostbyname(socket.gethostname())
    if device_ip is None:
      raise OSError(errno.ENETUNREACH, "Network is unreachable")
    if self.ip_address != device_ip:
      self.ip_address = device_ip
      self.remote_addr = None
      self.params_memory.put("NavigationDeviceAddress", device_ip)

    announcement = self.build_discovery_message()
    if destination is not None:
      data = json.dumps(announcement).encode("utf-8")
      # KYD: Both TMAP listeners write the same flag. Leave Naver's payload unchanged.
      if tmap_details and peer is not None:
        announcement["navi_debug"] = 1
        tmap_data = json.dumps(announcement).encode("utf-8")
      else:
        tmap_data = data
      for port in DISCOVERY_PORTS:
        channel.sendto(tmap_data if port in (7705, 17706) else data, (destination, port))
    if peer is None and not self.navd_active:
      self.navi_points = []
      self.navi_points_active = False


  def estimate_route_speed(self):
    guidance_level = self.guidance.guidance_level
    route_ready = (not self.params.get_bool("IsOffroad") and self.navi_points_active and LineString is not None and
                   (guidance_level > 1 or self.navd_active))
    if not route_ready:
      if self.navi_points_active:
        print("navi_points_active: ", self.navi_points_active, "guidance_level: ", guidance_level, "navd_active: ", self.navd_active)
        self.navi_points = []
        self.navi_points_active = False
      self.previous_guidance_level = guidance_level
      return [], [], 300

    location = self.guidance.vpPosPointLon, self.guidance.vpPosPointLat
    route, self.navi_points_start_index, origin = route_window(self.navi_points, self.navi_points_start_index, location, 300)
    if not route:
      return [], [], 300

    try:
      xy = vehicle_coordinates(route, origin, self.guidance.bearing)
    except Exception as error:
      print(f"[nav_service] invalid GPS path for navigation: {error}")
      xy = []
    points, distances = sample_path(xy, 10.0, LineString)
    if len(points) < 9:
      return points, distances, 300
    target = first_curve_speed(points, 10.0, self.guidance.nRoadLimitSpeed,
                               self.guidance.autoNaviSpeedDecelRate, self.sm["carState"].vEgo * 3.6, np.interp)
    return points, distances, target


  def build_discovery_message(self):
    # KYD: Preserve the discovery payload used by existing companion apps.
    header = dict(Kisa2=self.params.get("Version"), IsOnroad=not self.params.get_bool("IsOffroad"),
                  KisaRouteActive=self.navi_points_active, ip=self.ip_address, port=self.legacy_udp_port)
    self.controls_active, self.xState, self.trafficState = False, 0, 0
    speeds = (0, 0, 0)
    if header["IsOnroad"]:
      live = self.sm.alive
      if live["carState"]:
        car_state = self.sm["carState"]
        speeds = (car_state.vCruise, car_state.cruiseState.speed * 3.6, int(car_state.vEgoCluster * 3.6 + .5))
      if live["selfdriveState"]:
        self.controls_active = self.sm["selfdriveState"].active
      if live["longitudinalPlan"]:
        planner = self.sm["longitudinalPlan"]
        self.xState, self.trafficState = planner.xState, planner.trafficState

    speed_fields = dict(zip(("v_cruise_kph", "carcruiseSpeed", "v_ego_kph"), speeds, strict=True))
    return dict(header, **speed_fields, tbt_dist=self.guidance.xDistToTurn,
                sdi_dist=self.guidance.xSpdDist, active=self.controls_active,
                xState=self.xState, trafficState=self.trafficState)


  def receive_legacy_udp(self):
    for payload, sender in receive_datagrams(self.legacy_udp_port, "receive_legacy_udp", self._forget_legacy_sender):
      if self.remote_addr is None:
        print("Connected to: ", sender)
      self.remote_addr = sender
      try:
        self.guidance.ingest_packet(json.loads(payload.decode()))
      except Exception as error:
        print(f"receive_legacy_udp: json error...: {error}")
        print(payload)

  def _forget_legacy_sender(self):
    self.remote_addr = None

  @staticmethod
  def parse_kisa_data(data: bytes):
    try:
      text = data.decode("utf-8")
    except UnicodeDecodeError:
      print("Decoding error:", data)
      return {}
    values = {}
    for field in text.split("/"):
      key, sep, value = field.partition(":")
      if sep:
        try:
          value = int(value)
        except ValueError:
          pass
        values[key] = value
    return values

  def kisa_app_thread(self):
    for payload, _ in receive_datagrams(12345, "kisa_app_thread", broadcast=True):
      try:
        print(payload)
        self.guidance.update_kisa(self.parse_kisa_data(payload))
      except Exception as error:
        traceback.print_exc()
        print(f"kisa_app_thread: json error...: {error}")
        print(payload)

  def refresh_curve_speed_settings(self):
    self.autoCurveSpeedFactor = self.params.get("VisionCurveSensitivityPct")*0.01

  def calculate_curve_speed(self, sm):
    self.refresh_curve_speed_settings()
    if not sm.alive['carState'] and not sm.alive['modelV2']:
        return 250
    #print(len(sm['modelV2'].orientationRate.z))
    if len(sm['modelV2'].orientationRate.z) == 0:
        return 250

    return self.vturn_speed(sm['carState'], sm)

  def vturn_speed(self, CS, sm):
    TARGET_LAT_A = 1.9  # m/s^2

    modelData = sm['modelV2']
    v_ego = max(CS.vEgo, 0.1)
    # Set the curve sensitivity
    orientation_rate = np.array(modelData.orientationRate.z) * self.autoCurveSpeedFactor
    velocity = np.array(modelData.velocity.x)

    # Get the maximum lat accel from the model
    max_index = np.argmax(np.abs(orientation_rate))
    curv_direction = np.sign(orientation_rate[max_index])
    max_pred_lat_acc = np.amax(np.abs(orientation_rate) * velocity)

    # Get the maximum curve based on the current velocity
    max_curve = max_pred_lat_acc / (v_ego**2)

    # Set the target lateral acceleration
    adjusted_target_lat_a = TARGET_LAT_A

    # Get the target velocity for the maximum curve
    #turnSpeed = max(abs(adjusted_target_lat_a / max_curve)**0.5  * 3.6, self.autoCurveSpeedLowerLimit)
    turnSpeed = max(abs(adjusted_target_lat_a / max_curve)**0.5  * 3.6, 5)
    turnSpeed = min(turnSpeed, 250)
    return turnSpeed * curv_direction

  def handle_route(self, payload: list):
    valid_entries = [point for point in payload if isinstance(point, dict) and point.get("valid", True)] if payload else []
    self.navi_points_start_index = 0
    # KYD: A packet with no valid entries clears the previous route.
    if not valid_entries:
      print("Received route: 0 valid" if payload else "Received route: 0")
      self.navi_points = []
      self.navi_points_active = self.navd_active = False
      return

    route = []
    for entry in valid_entries:
      try:
        point = float(entry.get("x")), float(entry.get("y"))
      except Exception:
        continue
      route.append(point)
    self.navi_points = route
    self.navi_points_active = self.navd_active = True
    print("Received points:", len(route))
    if route:
      lon, lat = route[-1]
      try:
        self.params.put("NavDestination", {"latitude": lat, "longitude": lon, "place_name": "External Navi"})
      except Exception as error:
        print("NavDestination put error:", error)

  def _signal_context(self, now):
    serv = self.guidance
    navigation = {
      "age": now - serv.last_update_gps_time_navi,
      "lat": serv.vpPosPointLatNavi, "lon": serv.vpPosPointLonNavi,
      "bearing": serv.nPosAngle, "speed": serv.nPosSpeed,
      "turn": serv.nTBTTurnType, "turn_distance": serv.nTBTDist,
      "lane_points": serv.signal_lane_points,
    }
    gps = self.sm[self.gps_location_service]
    physical_gps = {
      "valid": bool(self.sm.valid[self.gps_location_service] and gps.hasFix),
      "age": now - self.sm.recv_time[self.gps_location_service],
      "lat": gps.latitude, "lon": gps.longitude, "bearing": gps.bearingDeg,
      "speed": gps.speed, "accuracy": gps.horizontalAccuracy,
    }
    return navigation, physical_gps

  def _refresh_signal_context(self):
    now = time.monotonic()
    if not getattr(self, '_directional_signal', None):
      return
    navigation, gps = self._signal_context(now)
    self.params_memory.put("TrafficLightContext", json.dumps(
      {"ts": now, "navigation": navigation, "gps": gps}))

  def _put_directional_signal(self, data):
    now = time.monotonic()
    navigation, physical_gps = self._signal_context(now)
    candidate = directional_signal(data, now, navigation, physical_gps)
    candidate['provider'] = data.get('_signal_provider', 'legacy')
    from openpilot.selfdrive.kisapilot.signal_timing import display_timing
    candidate.update(display_timing(data.get('_source_timestamp_ms'), time.time()))
    if not usable_signal(candidate):
      cloudlog.event("tmap_signal_rejected", raw=data, reason="invalid_or_unavailable")
      return False
    self._directional_signal = candidate
    cloudlog.event("tmap_signal_rx", raw=data, normalized=self._directional_signal)
    self._refresh_signal_context()
    self.params_memory.put("NavigationSignalSnapshot", json.dumps({"directional": self._directional_signal}))
    return True

  def _put_traffic_light(self, lamp, remaining, distance=0, lat=None, lon=None):
    def legacy_integer(value):
      try:
        return int(float(value or 0))
      except Exception:
        return 0

    seconds = legacy_integer(remaining)
    if seconds <= 0:
      return
    snapshot = dict(distance=legacy_integer(distance), lamp=lamp, remain=seconds, ts=time.monotonic())
    try:
      for name, coordinate in (("lat", lat), ("lon", lon)):
        if coordinate is not None:
          snapshot[name] = float(coordinate)
    except Exception:
      pass
    if (detail := getattr(self, "_directional_signal", None)) is not None:
      snapshot["directional"] = detail
    self.params_memory.put("NavigationSignalSnapshot", json.dumps(snapshot))

  def handle_traffic_light(self, payload: dict):
    if not isinstance(payload, dict):
      return
    cloudlog.event("tmap_sinf_rx", raw=payload)
    displayed = next((lamp for lamp in LEGACY_LAMP_PRIORITY if payload.get(f"{lamp}LightOn")), None)
    if displayed is None:
      return

    separate_movements = signal_from_sinf(payload)
    if not usable_signal(directional_signal(separate_movements, time.monotonic(), {}, {})):
      return
    provider = payload.get("_signal_provider", "legacy")
    last_detail_at = getattr(self, "_ssinf_times", {}).get(provider, -100.0)
    # KYD: Keep a fresh direction-specific feed ahead of the legacy summary from the same app.
    if time.monotonic() - last_detail_at > 1.5:
      self._put_directional_signal(dict(separate_movements, _signal_provider=provider))

    point = payload.get("location")
    lat, lon = normalized_position(point.get("latitude"), point.get("longitude")) if isinstance(point, dict) else (None, None)
    self._put_traffic_light(displayed, payload.get(f"{displayed}LightRemainTime", 0), payload.get("distance", 0), lat, lon)

  def handle_traffic_light_detail(self, d: dict):
    if not isinstance(d, dict):
      return

    d = dict(d)
    # A malformed ssinf must not suppress a valid sinf fallback.
    if not self._put_directional_signal(d):
      return
    self._ssinf_time = time.monotonic()
    if not hasattr(self, '_ssinf_times'):
      self._ssinf_times = {}
    self._ssinf_times[d.get('_signal_provider', 'legacy')] = self._ssinf_time
    d['lat'], d['lon'] = normalized_position(d.get('lat'), d.get('lon'))

    location = d.get("distance", 0), d.get("lat"), d.get("lon")
    # KYD: Keep left-turn precedence in the compatibility field and retain the independent movement data.
    for direction in ("left", "straight", "right", "uturn"):
      if movement_phase(d, direction) == "GREEN_LIGHT_ON":
        lamp = "green" if direction == "straight" else direction
        self._put_traffic_light(lamp, d.get(f"{direction}_remain_time", 0), *location)
        return

    longest_red = 0
    for direction in SIGNAL_MOVEMENTS:
      if movement_phase(d, direction) != "RED_LIGHT_ON":
        continue
      try:
        longest_red = max(longest_red, int(d.get(f"{direction}_remain_time", 0) or 0))
      except Exception:
        pass
    if longest_red > 0:
      self._put_traffic_light("red", longest_red, *location)

  def handle_complex_crossroad(self, packet: dict):
    if not isinstance(packet, dict):
      return
    raw_picture = packet.get("imageBase64")
    picture = raw_picture if isinstance(raw_picture, str) else ""
    picture_hash = self._crossroad_fingerprint(picture)
    descriptor = self._describe_crossroad_picture(packet)
    self._last_complex_crossroad = dict(show=bool(packet.get("show", False)),
                                        imageUrl=str(packet.get("imageUrl", "")), **descriptor,
                                        totalMeters=self._safe_int_or_none(packet.get("totalMeters"), minimum=0) or 0,
                                        remainRatio=self._safe_float_or_none(packet.get("remainRatio"), 0., 1.) or 0.,
                                        imageHash=picture_hash, ts=time.monotonic())
    self._write_navi_image_param(packet, picture, picture_hash, descriptor)

  @staticmethod
  def _crossroad_fingerprint(picture):
    if not picture:
      return ""

    # KYD: Hash the image without allocating a second buffer for the whole payload.
    digest = hashlib.sha256()
    chunk_size = 65536
    for start in range(0, len(picture), chunk_size):
      block = picture[start:start + chunk_size]
      digest.update(block.encode("ascii", "ignore"))
    return digest.hexdigest()[:16]

  def _describe_crossroad_picture(self, packet):
    fields = {key: str(packet.get(key, "")) for key in ("imageMime", "imageEncoding")}
    fields.update((key, self._safe_int_or_none(packet.get(key), minimum=0) or 0) for key in ("imageWidth", "imageHeight"))
    return fields


  @staticmethod
  def _safe_int_or_none(value, minimum=None, maximum=None):
    return finite_number(value, minimum, maximum, integer=True)

  @staticmethod
  def _safe_float_or_none(value, minimum=None, maximum=None):
    return finite_number(value, minimum, maximum)


  def _write_navi_image_param(self, packet, picture, picture_hash, descriptor):
    metadata_only = len(picture) > NAVI_IMAGE_BASE64_MAX_CHARS
    if metadata_only:
      print(f"navi image too large; metadata only size={len(picture)} hash={picture_hash}")
    record = dict(receivedMono=time.monotonic(), show=bool(packet.get("show", False)),
                  imageBase64="" if metadata_only else picture, **descriptor,
                  imageHash=picture_hash, imageUrl=str(packet.get("imageUrl", "")), imageTooLarge=metadata_only)
    try:
      self.params_memory.put(NAVI_IMAGE_PARAM, json.dumps(record, ensure_ascii=False))
    except Exception as error:
      print(f"navi image param error: {error}")


  def _extract_route_points(self, route):
    # External navigation sends x=longitude, y=latitude, as in handle_route.
    if not isinstance(route, list):
      return []
    points = []
    for point in route:
      if not isinstance(point, dict) or not point.get("valid", True):
        continue
      lon = self._safe_float_or_none(point.get("x"), minimum=-180, maximum=180)
      lat = self._safe_float_or_none(point.get("y"), minimum=-90, maximum=90)
      if lon is not None and lat is not None:
        points.append((lon, lat))
    return points

  def _route_summary(self, route):
    points = self._extract_route_points(route)
    return {"pointCount": len(points), "firstPoint": points[0] if points else None,
            "lastPoint": points[-1] if points else None}

  def _summarize_navi_event(self, event_type: str, packet: Any) -> dict[str, Any]:
    summary = {"type": event_type}
    if not isinstance(packet, dict):
      return summary
    payload = packet.get(event_type)
    if event_type in ("vrtx", "route"):
      return {**summary, **self._route_summary(payload)}
    if not isinstance(payload, dict):
      return {**summary, "keys": list(packet)[:10]}
    if event_type == "complexCrossroad":
      image = payload.get("imageBase64")
      summary.update(show=bool(payload.get("show", False)),
                     imageUrl=str(payload.get("imageUrl", ""))[:200],
                     imageMime=str(payload.get("imageMime", ""))[:64])
      for name in ("imageWidth", "imageHeight", "totalMeters"):
        summary[name] = self._safe_int_or_none(payload.get(name), minimum=0) or 0
      summary["remainRatio"] = self._safe_float_or_none(payload.get("remainRatio"), minimum=0., maximum=1.) or 0.
      summary["hasImageBase64"] = isinstance(image, str) and bool(image)
      summary["imageBase64Size"] = len(image) if isinstance(image, str) else 0
      return summary

    fields = {
      "rgdata": (("lat", "vpPosPointLat"), ("lon", "vpPosPointLon"), ("speed", "nPosSpeed"),
                 ("roadLimitSpeed", "nRoadLimitSpeed"), ("tbtDist", "nTBTDist"),
                 ("tbtTurnType", "nTBTTurnType"), ("sdiType", "nSdiType"), ("sdiDist", "nSdiDist")),
      "sinf": tuple((name, name) for name in ("distance", "redLightOn", "greenLightOn", "leftLightOn")),
      "ssinf": (("distance", "distance"), ("straight", "straight"), ("left", "left"),
                ("straightRemain", "straight_remain_time"), ("leftRemain", "left_remain_time")),
    }.get(event_type)
    if fields is None:
      summary["keys"] = list(packet)[:10]
    else:
      summary.update((key, payload.get(field)) for key, field in fields)
    return summary

  def _sdi_label(self, code: Any) -> str:
    try:
      number = int(code)
    except Exception:
      return ""
    return _NOTICE_LOG_LABELS.get(number, f"SDI type {number}")


  def _navi_debug_from_event(self, packet, kind, stamp):
    return debug_record(kind, packet, stamp, time.monotonic, self._normalize_rgdata,
                        self._extract_route_points, self._sdi_label)

  def _record_packet(self, packet, kind, timestamp):
    event = dict(
      receivedAt=datetime.now().astimezone().isoformat(timespec="milliseconds"),
      eventTimeMs=timestamp,
      type=kind,
      summary=self._summarize_navi_event(kind, packet),
    )
    with self._navi_event_lock:
      self._last_navi_event = event
      self._last_navi_event_by_type[kind] = event

  def _normalize_rgdata(self, rgdata: Any, raw_rgdata=None):
    if not isinstance(rgdata, dict):
      return rgdata

    # KYD: Flat fields take precedence over raw lane details and then nested fields.
    merged = dict(rgdata)
    if isinstance(raw_rgdata, dict):
      lane_fields = ('aheadLaneInfoData', 'nLaneDist', 'nLaneTurnCode', 'vpLanePointLat', 'vpLanePointLon', 'roadCate',
                     'nLaneCount', 'currentLane', 'nTBTNextRoadWidth')
      merged.update((field, raw_rgdata[field]) for field in lane_fields if field not in merged and field in raw_rgdata)
    groups = (rgdata.get(key) for key in ("guidance", "sdi", "lane"))
    for group in groups:
      if isinstance(group, dict):
        merged.update((key, value) for key, value in group.items() if key not in merged)
    return merged

  def _is_stale_rgdata(self, timestamp_ms: int):
    if timestamp_ms <= 0:
      return False, 0

    with self._rgdata_ts_lock:
      prior_timestamp = self._last_rgdata_timestamp_ms
      stale = timestamp_ms <= prior_timestamp
      if not stale:
        self._last_rgdata_timestamp_ms = timestamp_ms
      return stale, prior_timestamp

  def handle_unknown(self, obj: Any):
    print("[UNKNOWN]", str(obj)[:200])

  def _dispatch_obj(self, packet, ordered=False):
    if isinstance(packet, str):
      encoded = packet.strip()
      if not encoded:
        return
      try:
        packet = json.loads(encoded)
      except Exception:
        return self.handle_unknown(encoded[:200])
    elif packet is None:
      return
    if not isinstance(packet, dict):
      return self.handle_unknown(packet)

    # KYD: Use a single ordered scan for dispatch and the diagnostic event type.
    matched = tuple(key for key in _PACKET_HANDLERS if key in packet)
    kind = next((key for key in matched if packet[key] is not None), "unknown")
    try:
      timestamp = int(packet.get("timestamp_ms") or packet.get("timestamp") or 0)
    except Exception:
      timestamp = 0

    try:
      self._record_packet(packet, kind, timestamp)
    except Exception as error:
      print(f"navi event store error: {error}")

    if not matched:
      self.handle_unknown(dict(type=kind, keys=list(packet)[:10]))
      return
    for key in matched:
      self._apply_packet_event(key, packet, timestamp, ordered)

    try:
      debug = self._navi_debug_from_event(packet, kind, timestamp)
      self.params_memory.put(NAVI_DEBUG_PARAM, json.dumps(debug, ensure_ascii=False))
    except Exception as error:
      print(f"navi debug param error: {error}")

  def _apply_packet_event(self, kind, packet, timestamp, ordered):
    raw = packet[kind]
    if kind == "rgdata":
      if not ordered:
        stale, prior = self._is_stale_rgdata(timestamp)
        if stale:
          print(f"[STALE DROP] rgdata ts={timestamp} <= last={prior}")
          return
      raw = self._normalize_rgdata(raw, packet.get("raw_rgdata"))
    elif kind in ("ssinf", "sinf"):
      print(f"[NAVI {kind} RX] {json.dumps(raw, ensure_ascii=False)}", flush=True)
      if isinstance(raw, dict):
        raw = dict(raw, _source_timestamp_ms=timestamp, _signal_provider=packet.get("source", "legacy"))

    handler = getattr(self, _PACKET_HANDLERS[kind])
    try:
      handler(raw)
    except Exception as error:
      print(f"navi {kind} handler error: {error}")
      traceback.print_exc()

  def apply_guidance_update(self, d: dict):
    try:
      self.guidance.ingest_packet(d)
    except Exception as e:
      print("navigation_state update error:", e)

  def _navi_source_changed(self, source, addr):
    # Route/TBT follow the selected app; the latest valid signal is independent.
    self.remote_addr = addr
    self._last_complex_crossroad = {}
    self.params_memory.remove(NAVI_IMAGE_PARAM)
    self.handle_route([])
    self.guidance.select_source(source)
    cloudlog.event("navi_source_selected", source=source or "none", remote=str(addr))

  def _navi_transport_received(self, source, packet):
    raw = packet.get("raw_naver")
    raw = raw if isinstance(raw, dict) else {}
    safety = raw.get("safety")
    safety = safety[:16] if isinstance(safety, list) else []
    cloudlog.event("navi_guidance_rx", source=source, state=packet.get("navi_state"),
                   rgdata=packet.get("rgdata"), mode=raw.get("mode"),
                   safety=safety)

  def start_navigation_receiver(self, *, host="0.0.0.0", port=7712):
    mux = NaviSourceMux(self.receive_ordered_packet, self._navi_source_changed, self._navi_transport_received)
    self.navigation_receiver = NaviTcpServer(mux, port=port, host=host)
    thread = threading.Thread(target=self.navigation_receiver.serve, name="kisa-navigation-receiver", daemon=True)
    thread.start()
    return thread

  def receive_ordered_packet(self, packet):
    self._dispatch_obj(packet, ordered=True)


def main():
  from openpilot.selfdrive.kisapilot.crash_diagnostics import enable_crash_diagnostics
  fault_file = enable_crash_diagnostics()
  cloudlog.event('kisa_navigation_crash_diagnostics', fault_file=fault_file,
                 note='Python all-thread fatal stacks; native core collection uses system configuration')
  try:
    set_core_affinity([0, 1, 2, 3])
  except Exception:
    print("[nav_service] failed to set core affinity")

  navigation = NavigationService()
  navigation.start_navigation_receiver()
  while True:
    try:
      navigation.receive_legacy_udp()
    except Exception:
      cloudlog.exception("Kisa navigation UDP receive failed")
      time.sleep(10)


if __name__ == "__main__":
  main()
