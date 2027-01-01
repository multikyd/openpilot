import numpy as np
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL, DT_MDL

from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants

MIN_SPEED = 1.0
CONTROL_N = 17
CAR_ROTATION_RADIUS = 0.0
# This is a turn radius smaller than most cars can achieve
MAX_CURVATURE = 0.2
MAX_VEL_ERR = 5.0  # m/s

# EU guidelines
MAX_LATERAL_JERK = 5.0  # m/s^3
MAX_LATERAL_ACCEL_NO_ROLL = 3.0  # m/s^2
MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED = 4.5  # m/s^2

def apply_deadzone(error, deadzone):
  if error > deadzone:
    return error - deadzone
  if error < -deadzone:
    return error + deadzone
  return 0.


def get_lag_adjusted_curvature(CP, v_ego, psis, curvatures, steer_actuator_delay, distances, use_mpc_preview=False):
  # KYD: project heading along the predicted path distance at actuator response time.
  if len(psis) != CONTROL_N or len(curvatures) != CONTROL_N or len(distances) != CONTROL_N:
    psis = curvatures = distances = [0.0] * CONTROL_N

  speed = max(MIN_SPEED, v_ego)
  delay = max(0.01, steer_actuator_delay)
  steps = ModelConstants.T_IDXS[:CONTROL_N]
  initial_curvature = curvatures[0]
  heading = np.interp(delay, steps, psis)
  distance_at_delay = max(np.interp(delay, steps, distances), 0.001)
  requested_curvature = 2 * (heading / distance_at_delay) - initial_curvature
  # The heading extrapolation assumes a linear curvature ramp. For a
  # nonlinear MPC trajectory sample its actual delayed curvature instead.
  if use_mpc_preview and 6. < speed < 22. and delay <= steps[-1]:
    sampled = float(np.interp(delay, steps, curvatures))
    if np.isfinite(sampled) and np.isfinite(requested_curvature):
      weight = np.interp(speed, [6., 8., 18., 22.], [0., 1., 1., 0.])
      weight *= np.interp(max(abs(sampled), abs(requested_curvature)), [.0015, .003], [1., 0.])
      # Cap the change relative to extrapolation at 0.04 m/s² of lateral acceleration.
      bound = .04 / speed**2
      requested_curvature += weight * np.clip(sampled - requested_curvature, -bound, bound)
  return _limit_curvature_step(requested_curvature, initial_curvature, speed, DT_MDL)


def _limit_curvature_step(target, previous, speed, dt):
  # KYD: apply the same jerk-derived step limit to model and controller horizons.
  step_limit = (MAX_LATERAL_JERK / (speed ** 2)) * dt
  return np.clip(target, previous - step_limit, previous + step_limit)


def clamp(val, min_val, max_val):
  clamped_val = float(np.clip(val, min_val, max_val))
  return clamped_val, clamped_val != val

def smooth_value(val, prev_val, tau, dt=DT_MDL):
  alpha = 1 - np.exp(-dt/tau) if tau > 0 else 1
  return alpha * val + (1 - alpha) * prev_val

def clip_curvature(v_ego, prev_curvature, new_curvature, roll, *, e2e=False) -> tuple[float, bool]:
  # The curvature step approximates lateral jerk, see https://github.com/commaai/openpilot/pull/24755
  speed = max(v_ego, MIN_SPEED)
  requested = _limit_curvature_step(new_curvature, prev_curvature, speed, DT_CTRL)
  min_curvature, max_curvature = _lateral_curvature_bounds(speed, roll, e2e=e2e)
  limited, at_lateral_limit = clamp(requested, min_curvature, max_curvature)
  bounded, at_absolute_limit = clamp(limited, -MAX_CURVATURE, MAX_CURVATURE)
  return float(bounded), at_lateral_limit or at_absolute_limit


def _lateral_curvature_bounds(speed, roll, *, e2e=False):
  # KYD: blend the low-speed allowance into the highway lateral acceleration limit.
  speed_breakpoints = (80 / 3.6, 120 / 3.6)
  acceleration_limits = (MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED, MAX_LATERAL_ACCEL_NO_ROLL)
  permitted = MAX_LATERAL_ACCEL_NO_ROLL if e2e else float(np.interp(speed, speed_breakpoints, acceleration_limits))
  gravity = roll * ACCELERATION_DUE_TO_GRAVITY
  speed_squared = speed ** 2
  return (-permitted + gravity) / speed_squared, (permitted + gravity) / speed_squared


def should_stop(v_ego: float, a_target: float) -> bool:
  return bool(v_ego < 0.3 and a_target < 0.1)



def get_accel_from_plan(speeds, accels, t_idxs, action_t=DT_MDL, vEgoStopping=0.05):
  # KYD: return the current and peak speeds with the acceleration and stop prediction.
  if len(speeds) != len(t_idxs):
    return 0.0, 0.0 < vEgoStopping, 0.0, 0.0

  initial_speed, initial_accel = speeds[0], accels[0]
  response_speed, following_speed = np.interp((action_t, action_t + 1.0), t_idxs, speeds)
  speed_change = response_speed - initial_speed
  target_accel = 2 * speed_change / action_t - initial_accel
  stops_at_both_samples = response_speed < vEgoStopping and following_speed < vEgoStopping
  return target_accel, stops_at_both_samples, initial_speed, np.max(speeds)


def curv_from_psis(psi_target, psi_rate, vego, action_t):
  vego = np.clip(vego, MIN_SPEED, np.inf)
  curv_from_psi = psi_target / (vego * action_t)
  return 2*curv_from_psi - psi_rate / vego

def get_curvature_from_plan(yaws, yaw_rates, t_idxs, vego, action_t):
  psi_target = np.interp(action_t, t_idxs, yaws)
  psi_rate = yaw_rates[0]
  return curv_from_psis(psi_target, psi_rate, vego, action_t)
