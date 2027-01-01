#!/usr/bin/env python3
import math
import time
from numbers import Number

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.kisapilot.reboot_guard import reboot_requested
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, get_lag_adjusted_curvature, smooth_value
from openpilot.selfdrive.controls.lib.close_lead_mode import CloseLeadModelMode
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.stop_approach_guard import StopApproachGuard
from openpilot.selfdrive.controls.lib.model_lane_guard import LaneCurveExitGuard, ModelLaneGuard, LanePositionGuard, model_right_curve_exit
from openpilot.selfdrive.controls.lib.model_narrow_road_guard import ModelNarrowRoadGuard
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.constants import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

import numpy as np

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


def lane_curve_command(CP, v_ego, psis, curvatures, distances, actuator_delay,
                       smoothing_seconds, previous_curvature, steering_pressed, *, exit_limit=None, use_mpc_preview=False):
  # Keep the normal delay compensation for tracking. Only the existing
  # curve-exit limits replace it.
  tracking = exit_limit is not None and len(exit_limit) == 4
  use_mpc_preview = use_mpc_preview and not steering_pressed and (exit_limit is None or tracking)
  # Preview compensation must use the same smoothing time as the final filter.
  curvature = get_lag_adjusted_curvature(CP, v_ego, psis, curvatures,
                                        actuator_delay + smoothing_seconds, distances, use_mpc_preview)
  tau = smoothing_seconds
  if (not steering_pressed and v_ego > 6.0 and smoothing_seconds > 0.15 and
      np.all(np.isfinite([curvature, previous_curvature])) and
      (curvature * previous_curvature >= 0 or abs(previous_curvature) < 0.0005)):
    turn = float(np.interp(abs(curvature), [0.0006, 0.002], [0.0, 1.0]))
    entry = float(np.interp(abs(curvature) - abs(previous_curvature), [0.0001, 0.0008], [0.0, 1.0]))
    tau -= turn * entry * (smoothing_seconds - 0.15)
    curvature = get_lag_adjusted_curvature(CP, v_ego, psis, curvatures,
                                          actuator_delay + tau, distances, use_mpc_preview)
  # KYD: limit the unfiltered request once, before smoothing and normal jerk limits.
  if exit_limit is not None:
    side, remaining_turn, strength = exit_limit[:3]
    max_accel_change = exit_limit[3] if tracking else .65
    excess = side * curvature - remaining_turn
    if excess > 0.:
      curvature -= side * strength * min(excess, max_accel_change / v_ego**2)
  alpha = 1 - np.exp(-DT_CTRL / tau) if tau > 0 else 1.0
  return float(alpha * curvature + (1 - alpha) * previous_curvature), tau


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance',
                                   'kisaNavigation', 'lateralPlan', 'radarState',], poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.lane_curve_exit = LaneCurveExitGuard()
    self.stop_approach_guard = StopApproachGuard()
    self.model_lane_guard = ModelLaneGuard()
    self.lane_position_guard = LanePositionGuard()
    self.model_narrow_road_guard = ModelNarrowRoadGuard()
    self.narrow_guard_used = False
    self.lane_center_preference = self.params.get("LaneCenterOffset", return_default=True)
    self.camera_offset = self.params.get("CameraLateralOffsetM", return_default=True)

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)
    self.standstill_elapsed_timer = 0.0

    self.close_lead_mode = CloseLeadModelMode()
    self.lanefull_timer = 0

    self.timer = 0
    self.sr_rate = self.params.get("LiveSteeringRatioPct", return_default=True)
    self.custom_sr = self.params.get("ManualSteeringRatio", return_default=True)
    self.use_lane_line_curve_speed = self.params.get("LaneModeCurveThresholdKph", return_default=True)
    self.lat_smooth_seconds = LAT_SMOOTH_SECONDS if self.params.get("LateralSmoothingSec", return_default=True) < 0 else self.params.get("LateralSmoothingSec", return_default=True)
    self.steer_actuator_delay = self.params.get("SteeringDelaySec", return_default=True)


  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def state_control(self):
    # user params
    self.timer += 1
    if self.timer >= 300: # 3sec
      self.timer = 0
      self.sr_rate = self.params.get("LiveSteeringRatioPct")
      self.custom_sr = self.params.get("ManualSteeringRatio")
      self.use_lane_line_curve_speed = self.params.get("LaneModeCurveThresholdKph")
      self.lat_smooth_seconds = self.params.get("LateralSmoothingSec", return_default=True)
      if self.lat_smooth_seconds < 0:
        self.lat_smooth_seconds = LAT_SMOOTH_SECONDS
      self.steer_actuator_delay = self.params.get("SteeringDelaySec")
      self.camera_offset = self.params.get("CameraLateralOffsetM", return_default=True)
      self.lane_center_preference = self.params.get("LaneCenterOffset", return_default=True)

    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1) * (self.sr_rate/100)
    sr = max(self.custom_sr if self.custom_sr > 1.0 else sr, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if self.CP.lateralTuning.which() == 'torque':
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    gear = car.CarState.GearShifter
    driving_gear = CS.gearShifter not in (gear.neutral, gear.park, gear.reverse, gear.unknown)
    lateral_enabled = driving_gear

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    CC.latActive = ((self.sm['selfdriveState'].active or lateral_enabled) and CS.latEnabled and
                    not CS.steerFaultTemporary and not CS.steerFaultPermanent and not standstill)
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and self.CP.openpilotLongitudinalControl

    if reboot_requested(self.params):
      CC.enabled = False
      CC.latActive = False
      CC.longActive = False

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    t_since_plan = (self.sm.frame - self.sm.recv_frame['longitudinalPlan']) * DT_CTRL
    if self.sm.valid['longitudinalPlan'] and 0 <= t_since_plan < 0.3 and not long_plan.allowThrottle:
      pid_accel_limits = (pid_accel_limits[0], min(pid_accel_limits[1], 0.0))
    stop_observation_time = time.monotonic()
    accel, aTarget, jerk = self.LoC.update(
      CC.longActive, CS, long_plan, pid_accel_limits, t_since_plan, self.sm['radarState'],
      radar_stamp=self.sm.logMonoTime['radarState']*1e-9, observation_time=stop_observation_time,
      terminal_stop_ready=(0. <= t_since_plan < .15 and
                           self.sm.all_checks(['carState', 'radarState', 'longitudinalPlan']) and
                           0. <= stop_observation_time-self.sm.logMonoTime['carState']*1e-9 <= .1))
    actuators.accel = float(accel)
    actuators.aTarget = float(aTarget)
    actuators.jerk = float(jerk)

    # Steering PID loop and lateral MPC
    lat_plan = self.sm['lateralPlan']
    #self.lanefull_mode_enabled = (lat_plan.useLaneLines and abs(self.sm['kisaNavigation'].vTurnSpeed) > self.use_lane_line_curve_speed)
    v_turn = abs(self.sm['kisaNavigation'].vTurnSpeed)
    mode_now = time.monotonic()
    close_lead_model = self.close_lead_mode.update(
      mode_now, CS.vEgo, self.sm['radarState'].leadOne, model_v2.laneLineProbs,
      fresh=(self.sm.all_checks(['carState', 'radarState', 'modelV2']) and
             all(0. <= mode_now-self.sm.logMonoTime[name]*1e-9 <= .2
                 for name in ('carState', 'radarState', 'modelV2'))),
      enabled=(CC.latActive and model_v2.meta.laneChangeState == LaneChangeState.off))
    ready = (CS.e2eRequested and CS.canValid and not CS.brakePressed and
             (not CS.gasPressed or (not CC.enabled and not CC.longActive)) and
             self.sm.all_checks(['carState', 'modelV2']) and
             all(0. <= mode_now-self.sm.logMonoTime[k]*1e-9 <= .2 for k in ('carState', 'modelV2')))
    e2e_long = (ready and CS.e2eMode in (2, 3) and CC.longActive and long_plan.e2eLongActive and
                self.sm.all_checks(['longitudinalPlan']) and 0. <= mode_now-self.sm.logMonoTime['longitudinalPlan']*1e-9 <= .2)
    self.e2e_lat = bool(ready and CC.latActive and CS.e2eMode in (1, 3) and
                        not self.sm.valid['lateralManeuverPlan'] and model_v2.action.e2eLateral and
                        math.isfinite(model_v2.action.desiredCurvature))
    self.e2e_mode = int(self.e2e_lat) | (2 if e2e_long else 0)
    self.e2e_active = self.e2e_mode != 0
    self._update_lane_line_mode(lat_plan.useLaneLines and not close_lead_model and not self.e2e_lat, v_turn)

    steer_actuator_delay = self.sm['lateralDelay'].lateralDelay if self.steer_actuator_delay == 0.0 else self.steer_actuator_delay
    
    effective_lat_smoothing = self.lat_smooth_seconds
    model_lane_guard_used = False
    position_guard_used = False
    self.narrow_guard_used = False
    position_now = time.monotonic()
    exit_limit = None
    if CC.latActive and self.lanefull_mode_enabled and not self.sm.valid['lateralManeuverPlan']:
      fresh = (self.sm.all_checks(['carState', 'modelV2', 'lateralPlan']) and
               all(0. <= position_now-self.sm.logMonoTime[name]*1e-9 <= age
                   for name, age in (('carState', .1), ('modelV2', .15), ('lateralPlan', .15))))
      exit_limit = self.lane_curve_exit.limit(model_v2, lat_plan, CS, self.sm.logMonoTime['modelV2']*1e-9,
                                              fresh=fresh, camera_offset=self.camera_offset)
    else:
      self.lane_curve_exit.reset()

    def position_curvature(curvature, guarded=None):
      return self.lane_position_guard.update(
        model_v2, CS, curvature, curvature if guarded is None else guarded,
        self.sm.logMonoTime['modelV2']*1e-9, position_now,
        preference=self.lane_center_preference, camera_offset=self.camera_offset,
        actuator_delay=steer_actuator_delay,
        enabled=(self.sm.all_checks(['modelV2','carState']) and
                 0. <= position_now-self.sm.logMonoTime['carState']*1e-9 <= .1))

    # Observe the single-lane reference in both modes so a right-line dropout
    # at a mode change does not discard the last confirmed corridor width.
    self.model_narrow_road_guard.single_lane.update(
      model_v2, CS, model_v2.action.desiredCurvature,
      self.sm.logMonoTime['modelV2']*1e-9, position_now,
      model_mode=not self.lanefull_mode_enabled,
      enabled=(CC.latActive and not self.sm['kisaNavigation'].naviHighway and
               self.sm.all_checks(['modelV2', 'carState']) and
               0. <= position_now-self.sm.logMonoTime['carState']*1e-9 <= .1))
    if not CC.latActive:
      new_desired_curvature = self.curvature
    elif self.sm.valid['lateralManeuverPlan']:
      new_desired_curvature = self.sm['lateralManeuverPlan'].desiredCurvature if CC.latActive else self.curvature
    elif self.e2e_lat:
      new_desired_curvature = model_v2.action.desiredCurvature
      effective_lat_smoothing = 0.
    elif self.lanefull_mode_enabled:
      if len(lat_plan.curvatures) == 0:
        new_desired_curvature = self.curvature
      else:
        # The lane planner already applies lane-centre and position preferences.
        # Do not add the model-mode left recovery on top of that planned path.
        new_desired_curvature, effective_lat_smoothing = lane_curve_command(
          self.CP, CS.vEgo, lat_plan.psis, lat_plan.curvatures, lat_plan.distances,
          steer_actuator_delay, self.lat_smooth_seconds, self.desired_curvature, CS.steeringPressed,
          exit_limit=exit_limit,
          use_mpc_preview=(fresh and lat_plan.mpcSolutionValid and lat_plan.useLaneLines and
                           lat_plan.lProb >= .65 and lat_plan.rProb >= .65 and
                           not (CS.leftBlinker or CS.rightBlinker or CS.leftBlindspot or CS.rightBlindspot)))
    else:
      # Constrain the model action before smoothing; adding a correction after
      # this filter would feed it back as a new baseline every control tick.
      model_lane_guard_used = True
      guard_now = time.monotonic()
      guarded_curvature = self.model_lane_guard.update(
        model_v2, CS, model_v2.action.desiredCurvature,
        self.sm.logMonoTime['modelV2'] * 1e-9, guard_now,
        enabled=(self.sm.all_checks(['modelV2', 'carState']) and
                 0. <= guard_now-self.sm.logMonoTime['carState'] * 1e-9 <= .1),
        camera_offset=self.camera_offset, actuator_delay=steer_actuator_delay)
      self.narrow_guard_used = True
      guarded_curvature = self.model_narrow_road_guard.update(
        model_v2, CS, model_v2.action.desiredCurvature, guarded_curvature,
        self.sm.logMonoTime['modelV2']*1e-9, guard_now,
        enabled=(not self.sm['kisaNavigation'].naviHighway and
                 self.sm.all_checks(['modelV2', 'carState']) and
                 0. <= guard_now-self.sm.logMonoTime['carState']*1e-9 <= .1),
        actuator_delay=steer_actuator_delay)
      if not self.model_narrow_road_guard.active and not self.model_narrow_road_guard.single_lane.supported:
        position_guard_used = True
        guarded_curvature = position_curvature(model_v2.action.desiredCurvature, guarded_curvature)
      # Keep lane and boundary corrections authoritative. Shape only the
      # unmodified model request, before the existing smoothing and jerk limits.
      lead = self.sm['radarState'].leadOne
      tracking = (isinstance(self.LaC, LatControlAngle) and self.CP.brand == 'hyundai' and
                  driving_gear and CS.latEnabled and CS.canValid and CS.vEgo < 5. and
                  not (CS.leftBlinker or CS.rightBlinker or CS.gasPressed or CS.brakePressed or
                       CS.steerFaultTemporary or CS.steerFaultPermanent) and
                  self.sm.all_checks(['modelV2', 'carState']) and
                  0. <= guard_now-self.sm.logMonoTime['carState']*1e-9 <= .1)
      approach = (tracking and CC.longActive and not CS.steeringPressed and
                  CS.vEgo < 2.1 and CS.aEgo < -.2 and (long_plan.shouldStop or long_plan.aTarget < -.25) and
                  lead.present and 0. < lead.dRel < 10. and abs(lead.vLead) < .5 and
                  guarded_curvature == model_v2.action.desiredCurvature and
                  self.sm.all_checks(['radarState', 'longitudinalPlan']) and
                  all(0. <= guard_now-self.sm.logMonoTime[key]*1e-9 <= .2 for key in ('radarState', 'longitudinalPlan')))
      guarded_curvature = self.stop_approach_guard.update(
        guarded_curvature, self.curvature, model_v2, self.sm.logMonoTime['modelV2']*1e-9, guard_now,
        tracking=tracking, enabled=approach)
      # Reduce filter lag only once the model has started the requested maneuver.
      meta = model_v2.meta
      right_entry = (meta.laneChangeDirection == LaneChangeDirection.right and
                     CS.rightBlinker and not CS.leftBlinker and not CS.rightBlindspot and
                     guarded_curvature > max(0.0, self.desired_curvature))
      left_entry = (meta.laneChangeDirection == LaneChangeDirection.left and
                    CS.leftBlinker and not CS.rightBlinker and not CS.leftBlindspot and
                    guarded_curvature < min(0.0, self.desired_curvature))
      lane_change_entry = (meta.laneChangeState == LaneChangeState.laneChangeStarting and
                           not CS.steeringPressed and (right_entry or left_entry) and
                           self.sm.all_checks(['modelV2', 'carState']) and
                           0. <= guard_now-self.sm.logMonoTime['carState'] * 1e-9 <= .1 and
                           0. <= guard_now-self.sm.logMonoTime['modelV2'] * 1e-9 <= .15)
      right_curve_exit = model_right_curve_exit(
        model_v2, CS, guarded_curvature, self.desired_curvature, self.camera_offset,
        fresh=(self.sm.all_checks(['modelV2', 'carState']) and
               0. <= guard_now-self.sm.logMonoTime['carState']*1e-9 <= .1 and
               0. <= guard_now-self.sm.logMonoTime['modelV2']*1e-9 <= .15))
      new_desired_curvature = smooth_value(guarded_curvature, self.desired_curvature,
                                            0.06 if lane_change_entry or right_curve_exit else 0.1, dt=DT_CTRL)

    if not position_guard_used:
      self.lane_position_guard.reset()
    if not model_lane_guard_used:
      self.model_lane_guard.reset()
      self.stop_approach_guard.reset()
    if not self.narrow_guard_used:
      self.model_narrow_road_guard.reset(reset_reference=not CC.latActive)

    self.desired_curvature, curvature_limited = clip_curvature(CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll, e2e=self.e2e_lat)
    lat_delay = self.sm["lateralDelay"].lateralDelay + effective_lat_smoothing
    actuators.curvature = float(self.desired_curvature)
    angle_options = {}
    if isinstance(self.LaC, LatControlAngle) and self.e2e_lat:
      angle_options['e2e'] = True
    elif isinstance(self.LaC, LatControlAngle) and self.CP.brand == 'hyundai':
      # KYD: Limit straight stop/resume shaping to normal Hyundai model steering.
      lead = self.sm['radarState'].leadOne
      stopping = CC.longActive and (long_plan.shouldStop or
                                    (lead.present and 0. < lead.dRel < 15. and long_plan.aTarget < -.25 and CS.aEgo < -.2))
      angle_options['straight_stop_context'] = (
        model_v2, self.sm.logMonoTime['modelV2']*1e-9, position_now,
        driving_gear and CS.latEnabled and not (self.lanefull_mode_enabled or self.sm.valid['lateralManeuverPlan'] or
                                              CS.leftBlinker or CS.rightBlinker or CS.steeringPressed or CS.gasPressed or
                                              CS.brakePressed or CS.steerFaultTemporary or CS.steerFaultPermanent) and
        self.sm.all_checks(['modelV2', 'carState']) and
        0. <= position_now-self.sm.logMonoTime['carState']*1e-9 <= .1,
        stopping,
      )
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     self.steer_limited_by_safety, self.desired_curvature,
                                                     curvature_limited, lat_delay, **angle_options)
    actuators.torque = float(steer)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def _update_lane_line_mode(self, available, turn_speed):
    # KYD: hold a speed-based mode change for 50 ticks and exit immediately if lane data is lost.
    if not available:
      self.lanefull_mode_enabled = False
      self.lanefull_timer = 0
      return

    enabled = getattr(self, "lanefull_mode_enabled", False)
    threshold = self.use_lane_line_curve_speed - 5.0 if enabled else self.use_lane_line_curve_speed + 5.0
    request = turn_speed > threshold
    if request == enabled:
      self.lanefull_timer = 0
      return

    self.lanefull_timer = getattr(self, "lanefull_timer", 0) + 1
    if self.lanefull_timer >= 50:
      self.lanefull_mode_enabled = request
      self.lanefull_timer = 0

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)

    desired_kph = min(CS.vCruiseCluster, self.sm['kisaNavigation'].desiredSpeed)
    setSpeed = float(desired_kph * CV.KPH_TO_MS)
    speeds = self.sm['longitudinalPlan'].speeds
    if len(speeds):
      CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and speeds[-1] > 0.1
      vCluRatio = CS.vCluRatio if CS.vCluRatio > 0.5 else 1.0
      setSpeed = speeds[-1] / vCluRatio

    hudControl = CC.hudControl

    hudControl.guidanceLevel = self.sm['kisaNavigation'].guidanceLevel
    hudControl.atcDistance = self.sm['kisaNavigation'].xDistToTurn

    lp = self.sm['longitudinalPlan']
    if self.CP.pcmCruise:
      hudControl.setSpeed = float(max(30/3.6, desired_kph * CV.KPH_TO_MS))
    else:
      hudControl.setSpeed = setSpeed if lp.xState == 3 else float(desired_kph * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.e2eActive = self.e2e_active
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    radarState = self.sm['radarState']
    leadOne = radarState.leadOne
    hudControl.leadDistance = leadOne.dRel if leadOne.present else 0
    hudControl.leadRelSpeed = leadOne.vRel if leadOne.present else 0
    hudControl.leadRadar = 1 if leadOne.radar else 0
    hudControl.leadDPath = leadOne.dPath

    # KYD: The stock HUD uses the first maneuver above the model confidence threshold.
    maneuver = self.sm['modelV2'].meta.desireState
    hudControl.modelDesire = next((code for code in range(1, 5) if maneuver[code] > 0.1), 0) if len(maneuver) > 4 else 0

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture
    
    hudControl.e2eX = self.sm['longitudinalPlan'].e2eX
    hudControl.vTurnSpeed = self.sm['kisaNavigation'].vTurnSpeed
    hudControl.curvature = self.curvature

    CO = self.sm['carOutput']
    if self.sm['selfdriveState'].active:
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    cs.debugMsg1 = str(CO.actuatorsOutput.kisaLog1)
    if abs(self.lane_position_guard.accel) > 1e-4:
      cs.debugMsg1 += f" LPG={self.lane_position_guard.accel:+.2f}"
    if self.narrow_guard_used and CC.latActive and CS.vEgo <= 60./3.6:
      cs.debugMsg1 += f" NRG={self.model_narrow_road_guard.accel:+.3f}:{self.model_narrow_road_guard.reason}"
    if self.close_lead_mode.active:
      cs.debugMsg1 += " LCF=model"
    if abs(self.model_lane_guard.accel) > 1e-4:
      cs.debugMsg1 += f" MLG={self.model_lane_guard.side:+d}:{self.model_lane_guard.accel:+.2f}"
    #cs.debugMsg2 = str(CO.actuatorsOutput.kisaLog2)
    #cs.debugMsg3 = str(CO.actuatorsOutput.kisaLog3)
    CC.e2eStandstill = bool(CO.actuatorsOutput.e2eStandstill)

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    cs.activeLaneLine = self.lanefull_mode_enabled
    cs.e2eActive = self.e2e_active
    cs.e2eMode = self.e2e_mode

    cs.accel = float(CO.actuatorsOutput.accel)
    if CS.standstill or CS.cruiseState.standstill:
      self.standstill_elapsed_timer += DT_CTRL
    elif self.standstill_elapsed_timer and CS.vEgo < 1.4:
      self.standstill_elapsed_timer += DT_CTRL
    else:
      self.standstill_elapsed_timer = 0.0
    cs.standStillTimer = int(self.standstill_elapsed_timer)

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
