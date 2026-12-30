"""Brake-lamp display and target-associated observations for the C4 road view.

CPU work runs at <=10 Hz on one bounded copied ROI, with no work queue backlog.
"""
import os
import time
from concurrent.futures import ThreadPoolExecutor
import numpy as np
import raylib_nb as rl
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.ui.onroad.brake_vehicle_model import BrakeVehicleModel, fuse_observation, lamp_projection_valid
from openpilot.selfdrive.ui.onroad.brake_lights import (AdaptiveLamps, Observation, VehicleOutline, aligned_projection, copy_nv12_roi,
                                                        nv12_crop, on_vehicle, project_display, project_search, reproject_box)


# KYD: Track a radar lead in the displayed camera and publish brake-light observations.
class BrakeLightOverlay:
  def __init__(self):
    self.enabled = os.environ.get("LEAD_BRAKE_LIGHTS_UI", "1") != "0"
    self.pool = None  # lazily allocated; missing feature never prevents UI startup
    self.pending = None
    self.epoch = 0
    self.adaptive = AdaptiveLamps()
    self.vehicle_outline = VehicleOutline()
    self.show_search = os.environ.get("LEAD_BRAKE_SEARCH_UI", "0") == "1"
    self.previous = None
    self.display = None
    self.last_submit = -1.
    self.last_frame = None
    self.last_camera_frame = None
    self.last_camera_time = 0.
    self.last_log = None
    self.last_event = -30.
    self.retry_after = 0.
    self.context = None
    self.label_cache = None
    self.pending_sample = None
    self.vehicle_model = BrakeVehicleModel()
    self.last_outline = None
    self.last_vehicle_status = None
    self.last_vehicle_log = -10.
    self.model_roi = None
    self.brake_observation_pm = None
    self.brake_observation_active = False

  def clear(self):
    self.last_outline = None
    self.vehicle_model.clear()
    self.model_roi = None
    if self.previous is not None or self.display is not None:
      self.epoch += 1
      self.adaptive = AdaptiveLamps()
      self.vehicle_outline = VehicleOutline()
      cloudlog.event("lead_brake_lights_ui", state="HIDDEN", reason="TARGET_OR_DATA_LOST", display_only=True)
      self.last_log = ("HIDDEN", "TARGET_OR_DATA_LOST")
    self.previous = None
    self.display = None
    self.last_frame = None
    self.label_cache = None
    self.pending_sample = None
    if self.brake_observation_active:
      self._publish_brake_observation()

  @staticmethod
  def _aligned(found, roi):
    return aligned_projection(found, roi, .18)

  @staticmethod
  def _check_lamps(observation, model_body, roi, found_roi, step):
    # A newer box can arrive while a lamp job is running. Projected geometry
    # may veto an inconsistent ON, but must never supply positive evidence.
    if model_body is None or observation.state != 'ON':
      return observation
    body = reproject_box(model_body, roi, (0, 0, found_roi[2]/step, found_roi[3]/step))
    lamps = observation.lamps
    if not lamps or any(not on_vehicle(box, body, center=len(lamps) == 1 or i == 2) for i, box in enumerate(lamps)):
      return Observation(reason='OUTSIDE_VEHICLE')
    return observation

  def _publish_brake_observation(self, sample=None, observation=None):
    from openpilot.common.hardware import PC
    if PC:
      return
    from openpilot.cereal import messaging
    braking = bool(sample is not None and sample.get('radar_track_id', -1) >= 0 and
                   observation.state == 'ON' and observation.reason in ('CENTER_LAMP_RISE', 'BRIGHTNESS_RISE'))
    if not braking and not self.brake_observation_active:
      return
    if self.brake_observation_pm is None:
      self.brake_observation_pm = messaging.PubMaster(['leadBrakeObservation'])
    msg = messaging.new_message('leadBrakeObservation', valid=True)
    msg.leadBrakeObservation.braking = braking
    if braking:
      msg.leadBrakeObservation.frameMonoTime = round(sample['source_sof'] * 1e9)
      msg.leadBrakeObservation.radarTrackId = sample['radar_track_id']
      msg.leadBrakeObservation.distance = sample['d_rel']
    self.brake_observation_pm.send('leadBrakeObservation', msg)
    self.brake_observation_active = braking

  def label_sample(self, now):
    sample = self.label_cache
    if (not self.enabled or self.previous is None or sample is None or
        not 0 <= now-sample['mono'] <= .35 or not 0 <= now-sample['source_sof'] <= .4):
      return None
    return sample

  def latest_observation(self, now=None):
    now = time.monotonic() if now is None else now
    if not self.enabled or self.previous is None:
      return None
    observation = self.display[3] if self.display is not None and 0 <= now-self.display[0] <= .35 else None
    if observation is not None and observation.reason == 'CENTER_LAMP_UNOBSERVED':
      return observation
    hint = self.vehicle_model.current_state(self.model_roi, self.epoch, now) if self.model_roi is not None else None
    return fuse_observation(observation, hint) if observation is not None or hint is not None else None

  def close(self):
    self.clear()
    self.vehicle_model.close()
    if self.pool is not None:
      self.pool.shutdown(wait=False, cancel_futures=True)
      self.pool = None

  def render(self, view, rect, sm, config, calibration, stream):
    if not self.enabled:
      return
    now = time.monotonic()
    if now < self.retry_after:
      return
    try:
      self._render(view, rect, sm, config, calibration, stream, now)
    except Exception:
      # Optional diagnostics must not take down the driving UI.
      self.clear()
      self.pending = None
      self.retry_after = now+30.
      cloudlog.exception("lead_brake_lights_ui_error")

  def _render(self, view, rect, sm, config, calibration, stream, now):
    frame = view.frame
    camera_key = (stream, frame.frame_id) if frame is not None else None
    if camera_key != self.last_camera_frame:
      self.last_camera_frame, self.last_camera_time = camera_key, now
    fresh = all(sm.valid[s] and sm.alive[s] and now-sm.recv_time[s] < .35
                for s in ("modelV2", "radarState"))
    calibrated = sm.valid['extrinsicsCalibration'] and getattr(sm['extrinsicsCalibration'].calStatus, 'raw', sm['extrinsicsCalibration'].calStatus) == 1
    lead = sm['radarState'].leadOne
    if (frame is None or not fresh or not calibrated or not lead.present or
        now-self.last_camera_time > .3 or abs(int(sm['modelV2'].frameId)-int(frame.frame_id)) > 8):
      self.clear()
      return
    # VisionIPC source timestamp also rejects a stale frame newly received after a stall.
    stamp = view.client.timestamp_sof / 1e9
    if stamp <= 0 or abs(now-stamp) > .4:
      self.clear()
      return
    if (frame.width, frame.height) != (config.width, config.height):
      self.clear()
      return
    model = sm['modelV2']
    if len(model.position.x) < 2 or len(model.position.z) != len(model.position.x):
      self.clear()
      return
    distance = float(lead.dRel)+RADAR_TO_CAMERA
    height = sm['extrinsicsCalibration'].height
    if not height:
      self.clear()
      return
    ground = float(np.interp(distance, model.position.x, model.position.z))+height[0]
    projection = (config.intrinsics @ calibration, distance, float(lead.yRel), ground, (frame.height, frame.width))
    roi = project_search(*projection)
    if roi is None:
      self.clear()
      # No detection job, label or brake observation outside the original search limits.
      estimate = project_display(*projection)
      if estimate is not None:
        self._draw_outline(view, rect, estimate, None, False, now)
      return
    current = (now, distance, float(lead.yRel), float(lead.vRel), int(lead.radarTrackId), stream)
    context = (stream, tuple(np.round(calibration.ravel(), 3)))
    if self.previous is not None:
      t, d, y, vr, track, old_stream = self.previous
      changed = (now-t > .6 or old_stream != stream or
                 (track != current[4] and (track >= 0 or current[4] >= 0)) or
                 abs(distance-(d+vr*(now-t))) > max(1.5, d*.06) or abs(current[2]-y) > .6 or
                 (self.model_roi is not None and not self._aligned(self.model_roi, roi)) or context != self.context)
      if changed:
        self.clear()
    self.context = context
    self.previous = current
    self.model_roi = roi
    model_body = self.vehicle_model.tick(frame, roi, self.epoch, now, fps=rl.get_fps())
    if self.vehicle_model.status != self.last_vehicle_status or (self.vehicle_model.report is not None and now-self.last_vehicle_log >= 5.):
      cloudlog.event("lead_vehicle_model_ui", status=self.vehicle_model.status,
                     result=self.vehicle_model.report, frame_id=int(frame.frame_id),
                     radar_track_id=int(lead.radarTrackId), display_only=True)
      self.last_vehicle_status, self.last_vehicle_log = self.vehicle_model.status, now
    previous_display = self.display
    if self.pending is not None and self.pending.done():
      epoch, captured, result_roi, result_step, observation, frame_id, duration, rgb, body = self.pending.result()
      self.pending = None
      # KYD: Reject a shifted crop before it can publish or color the new lead.
      if epoch == self.epoch and not self._aligned(result_roi, roi):
        self.clear()
        return
      if epoch == self.epoch and now-captured < .35:
        observation = self._check_lamps(observation, model_body, roi, result_roi, result_step)
        self.display = (captured, result_roi, result_step, observation, body)
        shown = self.latest_observation(now)
        if self.pending_sample is not None and self.pending_sample['frame_id'] == frame_id:
          self._publish_brake_observation(self.pending_sample, observation)
          self.label_cache = dict(self.pending_sample, rgb=rgb, step=result_step, resampling='point', prediction=shown.state, legacy_prediction=observation.state,
                                  prediction_mono=captured, lamps=observation.lamps, reason=shown.reason)
        event = (shown.state, shown.reason)
        if event != self.last_log or now-self.last_event > 5.:
          state_changed = self.last_log is None or shown.state != self.last_log[0]
          if state_changed or now-self.last_event >= .5:
            cloudlog.event("lead_brake_lights_ui", state=shown.state, reason=shown.reason, legacy_state=observation.state,
                           lamps=len(observation.lamps), gains=list(observation.gains), frame_id=frame_id,
                           d_rel=float(lead.dRel), v_rel=float(lead.vRel), processing_ms=round(duration, 2),
                           roi=list(result_roi), step=result_step, lamp_boxes=list(observation.lamps),
                           vehicle_box=body,
                           display_only=True)
            self.last_log, self.last_event = event, now
    # Recheck a retained observation only. New results were checked before publication.
    if self.display is not None and self.display is previous_display:
      captured, found_roi, step, previous = self.display[:4]
      aligned = self._aligned(found_roi, roi)
      checked = self._check_lamps(previous, model_body, roi, found_roi, step) if aligned else None
      if checked is not previous:
        self.display = (captured, found_roi, step, checked, None) if aligned else None
        self.label_cache = None
        if self.brake_observation_active:
          self._publish_brake_observation()
    if self.pending is None and now-self.last_submit >= .1-1e-6 and self.last_frame != camera_key:
      copied, local_roi = copy_nv12_roi(frame, roi)
      state, epoch, frame_id = self.adaptive, self.epoch, int(frame.frame_id)
      prediction = self.latest_observation(now)
      self.pending_sample = dict(mono=now, capture_wall=time.time(), frame_id=frame_id,
                              source_sof=stamp, stream=int(stream), roi=list(roi),
                              radar_track_id=int(lead.radarTrackId), d_rel=float(lead.dRel),
                              y_rel=float(lead.yRel), v_rel=float(lead.vRel),
                              prediction=prediction.state if prediction else 'UNKNOWN',
                              prediction_mono=self.display[0] if self.display is not None and prediction else None)
      model_result = self.vehicle_model.result
      anchor = None
      if (model_body is not None and model_result is not None and 0 <= now-model_result[1] <= .6 and
          lamp_projection_valid(model_result[2], roi)):
        anchor = model_body
      def process(state=state, outline=self.vehicle_outline, copied=copied, crop=local_roi,
                  epoch=epoch, captured=now, result_roi=roi, frame_id=frame_id, anchor=anchor):
        begin = time.monotonic()
        rgb, result_step = nv12_crop(copied, crop)
        body_box = None
        if anchor is not None:
          x, y, w, h = anchor
          body_box = ((x-result_roi[0])/result_step, (y-result_roi[1])/result_step, w/result_step, h/result_step)
        result = state.update(rgb, captured, body_box)
        body = outline.update(rgb, result.lamps, captured)
        return epoch, captured, result_roi, result_step, result, frame_id, (time.monotonic()-begin)*1000, rgb, body
      if self.pool is None:
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="lead_lamps")
      self.pending = self.pool.submit(process)
      self.last_submit, self.last_frame = now, camera_key
    # KYD: all input to lamp detection and control has already been selected.
    shown = self.latest_observation(now)
    detected = model_body
    if detected is None and self.display is not None and 0 <= now-self.display[0] <= .35:
      body = self.display[4] if len(self.display) > 4 else None
      if body is not None:
        found_roi, step = self.display[1:3]
        detected = reproject_box(body, (0, 0, found_roi[2]/step, found_roi[3]/step), roi)
    self._draw_outline(view, rect, roi, detected, shown is not None and shown.state == 'ON', now)

  def _draw_outline(self, view, rect, roi, detected, braking, now):
    # Rendering failures must not clear valid brake observations.
    try:
      self._paint_outline(view, rect, roi, detected, braking, now)
    except Exception:
      if now >= getattr(self, 'next_draw_log', 0.):
        self.next_draw_log = now + 30.
        cloudlog.exception("lead_outline_draw_error")

  def _paint_outline(self, view, rect, roi, detected, braking, now):
    frame = view.frame
    transform = view._calc_frame_matrix(rect)
    sx, sy = rect.width*transform[0, 0]/frame.width, rect.height*transform[1, 1]/frame.height
    ox = rect.x+(rect.width-frame.width*sx)/2+transform[0, 2]*rect.width/2
    oy = rect.y+(rect.height-frame.height*sy)/2+transform[1, 2]*rect.height/2
    def screen(box):
      x, y, w, h = box
      return rl.Rectangle(float(ox+x*sx), float(oy+y*sy), float(w*sx), float(h*sy))
    if self.show_search and self.model_roi is not None:
      rl.draw_rectangle_lines_ex(screen(roi), 1., rl.Color(65,220,245,90))
    if detected is not None:
      self.last_outline = (now, roi, detected)
    elif self.last_outline is not None:
      # Bridge a brief miss from the last measured box, never from a held frame.
      captured, previous, body = self.last_outline
      if 0 <= now-captured <= .30 and aligned_projection(previous, roi, .25):
        detected = reproject_box(body, previous, roi)
      else:
        self.last_outline = None

    if detected is not None:
      bounds = screen(detected)
      color = rl.Color(255,145,0,255) if braking else rl.Color(0,220,255,255)
      rl.draw_rectangle_lines_ex(bounds, 8., rl.Color(0,0,0,230))
      rl.draw_rectangle_lines_ex(bounds, 5., color)
      return

    # Approximate a 1.8 m wide vehicle inside the 2.2 m search plane.
    x, y, w, h = roi
    bounds = screen((x+w*.09, y+h*.16, w*.82, h*.81))
    color = rl.Color(255,145,0,180) if braking else rl.Color(110,220,255,170)
    x, y, w, h = bounds.x, bounds.y, bounds.width, bounds.height
    for dx, dy in ((w, 0.), (0., h)):
      count = max(2, min(12, round((dx+dy)/18)))
      for i in range(count):
        a, b = i/count, (i+.65)/count
        for ox, oy in ((x, y), (x+w-dx, y+h-dy)):
          rl.draw_line_ex(rl.Vector2(ox+a*dx, oy+a*dy), rl.Vector2(ox+b*dx, oy+b*dy), 3., color)
