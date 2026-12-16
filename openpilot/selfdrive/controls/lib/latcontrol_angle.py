import math

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.stopping_steering import StoppingSteering, StraightStopSteering

# TODO This is speed dependent
STEER_ANGLE_SATURATION_THRESHOLD = 2.5  # Degrees


class LatControlAngle(LatControl):
  def __init__(self, CP, CI, dt):
    super().__init__(CP, CI, dt)
    self.sat_check_min_speed = 5.
    self.stopping_steering = StoppingSteering()
    self.straight_stop = StraightStopSteering()
    self.use_steer_limited_by_safety = CP.brand == "tesla"

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, curvature_limited, lat_delay, *, straight_stop_context=None, e2e=False):
    angle_log = log.ControlsState.LateralAngleState.new_message()

    if not active:
      angle_log.active = False
      angle_steers_des = float(CS.steeringAngleDeg)
    else:
      angle_log.active = True
      angle_steers_des = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll))
      angle_steers_des += params.angleOffsetDeg

    angle_steers_des = self.stopping_steering.update(
      angle_steers_des, CS.steeringAngleDeg, CS.vEgo, CS.aEgo,
      enabled=active and not e2e, driver=CS.steeringPressed, gas=CS.gasPressed,
      blinker=CS.leftBlinker or CS.rightBlinker)

    if e2e:
      self.straight_stop.reset()
    elif straight_stop_context is not None:
      model, stamp, now, enabled, stopping = straight_stop_context
      neutral = math.degrees(VM.get_steer_from_curvature(0., CS.vEgo, params.roll)) + params.angleOffsetDeg
      angle_steers_des = self.straight_stop.update(
        angle_steers_des, CS.steeringAngleDeg, neutral, CS.vEgo, now, model, stamp,
        active=active, standstill=CS.standstill, enabled=enabled, stopping=stopping,
      )

    if self.use_steer_limited_by_safety:
      # these cars' carcontrollers calculate max lateral accel and jerk, so we can rely on carOutput for saturation
      angle_control_saturated = steer_limited_by_safety
    else:
      # for cars which use a method of limiting torque such as a torque signal (Nissan and Toyota)
      # or relying on EPS (Ford Q3), carOutput does not capture maxing out torque  # TODO: this can be improved
      angle_control_saturated = abs(angle_steers_des - CS.steeringAngleDeg) > STEER_ANGLE_SATURATION_THRESHOLD
    angle_log.saturated = bool(self._check_saturation(angle_control_saturated, CS, False, curvature_limited))
    angle_log.steeringAngleDeg = float(CS.steeringAngleDeg)
    angle_log.steeringAngleDesiredDeg = angle_steers_des
    return 0, float(angle_steers_des), angle_log
