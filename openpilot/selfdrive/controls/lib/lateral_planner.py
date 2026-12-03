import time
import numpy as np
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.lateral_mpc_lib.lat_mpc import LateralMpc
from openpilot.selfdrive.controls.lib.lateral_mpc_lib.lat_mpc import N as LAT_MPC_N
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, MIN_SPEED
# from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
import openpilot.cereal.messaging as messaging
from openpilot.cereal import log

from openpilot.common.params import Params
# KYD: Build the lane-based reference path before lateral MPC.
from openpilot.selfdrive.controls.lib.lane_path import LanePlanner

TRAJECTORY_SIZE = 33
CAMERA_OFFSET = Params().get("CameraLateralOffsetM", return_default=True) if Params().get("CameraLateralOffsetM", return_default=True) is not None else 0.04 # default 0.04


PATH_COST = 1.0
LATERAL_MOTION_COST = 0.11
LATERAL_ACCEL_COST = Params().get("LatMpcAccelCost", return_default=True) * 0.01 if Params().get("LatMpcAccelCost", return_default=True) is not None else 0.0
LATERAL_JERK_COST = Params().get("LatMpcJerkCost", return_default=True) * 0.01 if Params().get("LatMpcJerkCost", return_default=True) is not None else 0.04


# Extreme steering rate is unpleasant, even
# when it does not cause bad jerk.
# TODO this cost should be lowered when low
# speed lateral control is stable on all cars
STEERING_RATE_COST = Params().get("LatMpcSteeringRateCost", return_default=True) if Params().get("LatMpcSteeringRateCost", return_default=True) is not None else 700


def get_lane_center_curvature(measured_curvature, t_idxs, yaw_rate, speeds, preview_horizon=1.5):
  predicted = np.abs(np.asarray(yaw_rate) / np.clip(speeds, MIN_SPEED, np.inf))
  preview = np.interp([0.0, min(.75, preview_horizon), preview_horizon], t_idxs, predicted)
  return float(np.max(np.append(preview, abs(measured_curvature))))


class LateralPlanner:
  def __init__(self, CP, debug=False):
    #self.DH = DesireHelper()

    # Vehicle model parameters used to calculate lateral movement of car
    self.factor1 = CP.wheelbase - CP.centerToFront
    self.factor2 = CP.centerToFront / (CP.wheelbase * CP.tireStiffnessRearPerMass)
    self.last_cloudlog_t = 0
    self.solution_invalid_cnt = 0

    horizon = TRAJECTORY_SIZE
    self.path_xyz, self.velocity_xyz = np.zeros((horizon, 3)), np.zeros((horizon, 3))
    self.v_plan, self.plan_a, self.plan_yaw, self.plan_yaw_rate, self.y_pts = (
      np.zeros(horizon) for _ in range(5)
    )
    self.t_idxs = np.arange(horizon)
    self.x_sol = np.zeros((horizon, 4), dtype=np.float32)
    self.v_ego = MIN_SPEED
    self.l_lane_change_prob = self.r_lane_change_prob = 0.0

    self.debug_mode = debug
    self.params = Params()
    self.LP = LanePlanner()
    self.latDebugText = ""
    self.readParams = 0
    self.lanelines_active = self.lanelines_active_tmp = self.useLaneLineMode = False
    self.useLaneLineSpeedApply = self.params.get("LaneModeMinSpeedKph")
    self.d_path_w_lines_xyz = np.zeros((horizon, 3))

    self.lat_mpc = LateralMpc()
    self.reset_mpc(np.zeros(4))
    self.curve_speed = 0
    self.lanemode_possible_count = 0
    self.laneless_only = True

    self.lateralPathCost = self.params.get("LatMpcPathCost") * 0.01
    self.lateralMotionCost = self.params.get("LatMpcMotionCost") * 0.01

  def reset_mpc(self, x0=None):
    if x0 is None:
      x0 = np.zeros(4)
    self.x0 = x0
    self.lat_mpc.reset(x0=self.x0)

  def _refresh_tuning(self, car_state):
    # KYD: refresh the live MPC weights and the lane-mode speed setting together.
    global LATERAL_ACCEL_COST, LATERAL_JERK_COST, STEERING_RATE_COST
    self.readParams -= 1
    if self.readParams > 0:
      return
    self.readParams = 100
    self.useLaneLineSpeedApply = car_state.useLaneLineSpeed
    self.lateralPathCost = self.params.get("LatMpcPathCost") * 0.01
    self.lateralMotionCost = self.params.get("LatMpcMotionCost") * 0.01
    LATERAL_ACCEL_COST = self.params.get("LatMpcAccelCost") * 0.01
    LATERAL_JERK_COST = self.params.get("LatMpcJerkCost") * 0.01
    STEERING_RATE_COST = self.params.get("LatMpcSteeringRateCost")

  def _load_model_reference(self, model):
    # KYD: keep the prior trajectory when the model frame is incomplete.
    if len(model.position.x) != TRAJECTORY_SIZE or len(model.orientation.x) != TRAJECTORY_SIZE:
      return
    position, velocity = model.position, model.velocity
    self.path_xyz = np.column_stack((position.x, position.y, position.z))
    self.t_idxs = np.array(position.t)
    self.plan_yaw, self.plan_yaw_rate = np.array(model.orientation.z), np.array(model.orientationRate.z)
    self.velocity_xyz = np.column_stack((velocity.x, velocity.y, velocity.z))
    self.v_plan = np.clip(np.linalg.norm(self.velocity_xyz, axis=1), MIN_SPEED, np.inf)
    self.v_ego = self.v_plan[0]
    self.plan_a = np.array(model.acceleration.x)
    if velocity.x[-1] < velocity.x[0] * 0.1:
      self.lanemode_possible_count, self.laneless_only = 0, True
    else:
      self.lanemode_possible_count += 1
      if self.lanemode_possible_count > int(1 / DT_MDL):
        self.laneless_only = False

  def update(self, sm, driving_policy):
    car_state = sm['carState']
    self._refresh_tuning(car_state)
    observed_curvature = sm['controlsState'].curvature
    road_speed = max(car_state.vEgo, MIN_SPEED)
    self.v_ego = road_speed
    self.curve_speed = sm['kisaNavigation'].vTurnSpeed
    model = sm['modelV2']
    self._load_model_reference(model)
    self._apply_lane_reference(sm, driving_policy, model, road_speed, observed_curvature)
    self._run_lateral_mpc(observed_curvature)

  def _apply_lane_reference(self, sm, policy, model, road_speed, curvature):
    # KYD: update lane geometry before switching modes and keep yaw aligned to the blended path.
    lane = self.LP
    lane.parse_model(model)
    speed_kph = road_speed * 3.6
    threshold = self.useLaneLineSpeedApply
    if threshold == 0 or self.laneless_only:
      self.useLaneLineMode = False
    elif speed_kph >= threshold + 5:
      self.useLaneLineMode = True
    elif speed_kph < threshold - 5:
      self.useLaneLineMode = False

    maneuver_requested = model.meta.desire != log.Desire.none or policy.atc_active
    lane.lane_change_multiplier = 0.0 if maneuver_requested else 1.0
    lane.lanefull_mode = self.useLaneLineMode
    lane.lane_width_left, lane.lane_width_right = model.meta.laneWidthLeft, model.meta.laneWidthRight
    lane.curvature = curvature
    preview = (curvature, self.t_idxs, self.plan_yaw_rate, self.v_plan)
    lane.lane_center_curvature = get_lane_center_curvature(*preview)
    lane.lane_position_ready = bool(sm.all_checks(service_list=['carState', 'modelV2']))
    lane.narrow_road_curvature = get_lane_center_curvature(*preview, preview_horizon=.75)
    lane.narrow_right_ready = bool(sm['carControl'].latActive and
                                  sm.all_checks(service_list=['carState', 'modelV2', 'carControl']))
    lane.single_lane_highway = bool(sm['kisaNavigation'].naviHighway)
    self.path_xyz, self.lanelines_active = lane.get_d_path(
      sm['carState'], road_speed, self.t_idxs, self.path_xyz, self.curve_speed)
    if self.lanelines_active or lane.lane_release_remaining > 0.:
      self.plan_yaw, self.plan_yaw_rate = yaw_from_path_no_scipy(self.path_xyz, self.v_plan)
    self.latDebugText = lane.debugText

  def _run_lateral_mpc(self, measured_curvature):
    self.lat_mpc.set_weights(self.lateralPathCost, self.lateralMotionCost,
                             LATERAL_ACCEL_COST, LATERAL_JERK_COST,
                             STEERING_RATE_COST)

    horizon = slice(0, LAT_MPC_N + 1)
    references = (self.path_xyz[horizon, 1], self.plan_yaw[horizon], self.plan_yaw_rate[horizon])
    self.y_pts = references[0]
    assert all(len(reference) == horizon.stop for reference in references)
    vehicle_slip = np.clip(self.factor1 - (self.factor2 * self.v_plan**2), 0.0, np.inf)
    vehicle_parameters = np.column_stack((self.v_plan, vehicle_slip))
    self.lat_mpc.run(self.x0, vehicle_parameters, *references)
    # init state for next iteration
    # mpc.u_sol is the desired second derivative of psi given x0 curv state.
    # with x0[3] = measured_yaw_rate, this would be the actual desired yaw rate.
    # instead, interpolate x_sol so that x0[3] is the desired yaw rate for lat_control.
    self.x0[3] = np.interp(DT_MDL, self.t_idxs[:LAT_MPC_N + 1], self.lat_mpc.x_sol[:, 3])

    #  Check for infeasible MPC solution
    mpc_nans = np.isnan(self.lat_mpc.x_sol[:, 3]).any()
    t = time.monotonic()
    if mpc_nans or self.lat_mpc.solution_status != 0:
      self.reset_mpc()
      self.x0[3] = measured_curvature * self.v_ego
      if t > self.last_cloudlog_t + 5.0:
        self.last_cloudlog_t = t
        cloudlog.warning("Lateral mpc - nan: True")

    if self.lat_mpc.cost > 1e6 or mpc_nans:
      self.solution_invalid_cnt += 1
    else:
      self.solution_invalid_cnt = 0
  
    self.x_sol = self.lat_mpc.x_sol

  def publish(self, sm, pm):
    message = messaging.new_message('lateralPlan')
    message.valid = sm.all_checks(service_list=['carState', 'controlsState', 'modelV2'])
    plan = message.lateralPlan
    plan.modelMonoTime = sm.logMonoTime['modelV2']
    plan.dPathPoints = self.y_pts.tolist()
    self._write_solver_trajectory(plan)
    plan.lProb, plan.rProb = float(self.LP.lll_prob), float(self.LP.rll_prob)
    plan.useLaneLines, plan.laneWidth = self.lanelines_active, float(self.LP.lane_width)
    plan.position.x, plan.position.y = (self.x_sol[:, axis].tolist() for axis in (0, 1))
    plan.position.z = self.path_xyz[:, 2].tolist()
    self.x_sol = self.lat_mpc.x_sol
    plan.latDebugText = self._lane_debug_text()
    pm.send('lateralPlan', message)

  def _write_solver_trajectory(self, plan):
    # KYD: convert the MPC yaw references into the curvature fields consumed by controls.
    solution = self.lat_mpc.x_sol[:CONTROL_N]
    plan.psis, plan.distances = solution[:, 2].tolist(), solution[:, 0].tolist()
    speed = np.maximum(self.v_plan[:CONTROL_N], 6.0) if len(self.v_plan) == TRAJECTORY_SIZE else self.v_ego
    plan.curvatures = (solution[:, 3] / speed).tolist()
    rate_speed = max(self.v_ego, 6.0)
    plan.curvatureRates = [float(rate.item() / rate_speed) for rate in self.lat_mpc.u_sol[:CONTROL_N - 1]] + [0.0]
    plan.mpcSolutionValid = bool(self.solution_invalid_cnt < 2)
    plan.solverExecutionTime = self.lat_mpc.solve_time
    if self.debug_mode:
      plan.solverCost = self.lat_mpc.cost
      plan.solverState = log.LateralPlan.SolverState.new_message()
      plan.solverState.x = self.lat_mpc.x_sol.tolist()
      plan.solverState.u = self.lat_mpc.u_sol.flatten().tolist()

  def _lane_debug_text(self):
    return (
      f"{'lanemode' if self.lanelines_active else 'laneless'} | " +
      f"{self.LP.lane_width_left:.1f}m | " +
      f"{self.LP.lane_width:.1f}m | " +
      f"{self.LP.lane_width_right:.1f}m | " +
      f"{f'offset={self.LP.offset_total * 100.0:.1f}cm turn={np.clip(self.curve_speed, -200, 200):.0f}km/h' if self.lanelines_active else ''}"
      f" | pos={self.LP.lane_position_class} camEq={self.LP.effective_camera_offset:.3f} shift={self.LP.lane_position_offset * 100.:+.1f}cm"
      f" narrowR={self.LP.narrow_right_shift * 100.:+.1f}cm"
      f" bound={self.LP.boundary_shift * 100.:+.1f}cm"
    )



def smooth_moving_avg(arr, window=5):
  if window < 2:
    return arr
  if window % 2 == 0:
    window += 1
  pad = window // 2
  arr_pad = np.pad(arr, (pad, pad), mode='edge')
  kernel = np.ones(window) / window
  return np.convolve(arr_pad, kernel, mode='same')[pad:-pad]

def yaw_from_path_no_scipy(path_xyz, v_plan, smooth_window=5,
                           clip_rate=2.0, align_first_yaw=None):

  # KYD: differentiate the smoothed path along arc length and use a longer filter at low speed.
  low_speed = (float(np.asarray(v_plan)[0]) if len(v_plan) else 0.0) <= 6.0
  window = max(smooth_window, 9) if low_speed else smooth_window
  points = path_xyz[:, :2].astype(float)
  count = points.shape[0]
  if count < 5:
    return np.zeros(count, np.float32), np.zeros(count, np.float32)

  dx, dy = np.diff(points, axis=0).T
  station = np.empty(count, dtype=float)
  station[0] = 0.0
  station[1:] = np.cumsum(np.maximum(np.sqrt(dx * dx + dy * dy), .05))
  if station[-1] < 0.5:
    return np.zeros(count, np.float32), np.zeros(count, np.float32)

  smoothed = np.column_stack(tuple(smooth_moving_avg(axis, window) for axis in points.T))
  tangent = np.gradient(smoothed, station, axis=0)
  x_prime, y_prime = tangent.T
  x_second, y_second = np.gradient(tangent, station, axis=0).T
  scale = np.maximum((x_prime * x_prime + y_prime * y_prime) ** 1.5, 1e-9)
  curvature = (x_prime * y_second - y_prime * x_second) / scale
  rates = curvature * np.asarray(v_plan, dtype=float)
  if low_speed:
    rates = smooth_moving_avg(rates, window=7)

  heading = np.unwrap(np.arctan2(y_prime, x_prime))
  if align_first_yaw is not None:
    heading -= heading[0] - float(align_first_yaw)
  heading = np.where(np.isfinite(heading), heading, 0.0)
  rates = np.clip(np.where(np.isfinite(rates), rates, 0.0), -abs(clip_rate), abs(clip_rate))
  return heading.astype(np.float32), rates.astype(np.float32)
