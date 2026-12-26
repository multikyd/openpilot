import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.stop_approach import TerminalStopRelease
from openpilot.selfdrive.controls.lib.final_stop_cushion import FinalStopCushion
from openpilot.selfdrive.controls.lib.e2e_signal_stop import signal_stop_cushion

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(CP, active, long_control_state, v_ego,
                             should_stop, brake_pressed, cruise_standstill, a_ego, stopping_accel, radarState):
  if not active:
    return LongCtrlState.off

  can_start = not (should_stop or cruise_standstill or brake_pressed)
  if long_control_state in (LongCtrlState.off, LongCtrlState.stopping):
    if can_start:
      return LongCtrlState.starting if CP.startingState else LongCtrlState.pid
    return LongCtrlState.stopping

  if long_control_state not in (LongCtrlState.starting, LongCtrlState.pid):
    return long_control_state
  if not should_stop:
    return LongCtrlState.pid if v_ego > CP.vEgoStarting else long_control_state

  # KYD: a close lead can force the stop transition before the acceleration threshold.
  stop_threshold = stopping_accel if stopping_accel < 0.0 else -0.5
  lead = radarState.leadOne
  close_lead = lead.present and lead.dRel < 4.0
  if a_ego > stop_threshold or close_lead or long_control_state == LongCtrlState.starting:
    return LongCtrlState.stopping
  return long_control_state


class LongControl:
  def __init__(self, CP):
    self.CP = CP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController((CP.longitudinalTuning.kpBP, CP.longitudinalTuning.kpV),
                             (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self.terminal_stop_release = TerminalStopRelease()
    self.final_stop_cushion = FinalStopCushion()


    self.params = Params()
    self.readParamCount = 0
    self.stopping_accel = 0
    self.j_lead = 0.0

    self.use_accel_pid = CP.brand == "toyota"

    self.stopping_accel = self.params.get("StoppingStateAccelMps2")

  def reset(self):
    self.pid.reset()

  def update(self, active, CS, long_plan, accel_limits, t_since_plan, radarState, radar_stamp=0., observation_time=0., terminal_stop_ready=False):

    holding = CS.softHoldActive > 0
    feedforward, target_speed, target_jerk = long_plan.aTarget, long_plan.vTargetNow, long_plan.jTargetNow
    lead = radarState.leadOne
    close_lead = self._near_stationary_lead(CS, lead)
    stop_requested = long_plan.shouldStop
    if close_lead:
      # KYD: keep braking while a nearby stopped lead and the plan still require a stop.
      plan_settled = target_speed <= 0.05 and feedforward <= 0.0
      already_stopping = self.long_control_state == LongCtrlState.stopping
      stop_requested = stop_requested or (already_stopping and plan_settled) or lead.dRel <= 2.2

    self._refresh_live_tuning()

    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    phase = long_control_state_trans(
      self.CP, active, self.long_control_state, CS.vEgo, stop_requested, CS.brakePressed,
      CS.cruiseState.standstill, CS.aEgo, self.stopping_accel, radarState)
    self.long_control_state = LongCtrlState.stopping if active and holding else phase
    output_accel = self._accel_for_phase(CS, lead, holding, close_lead, target_speed, feedforward)

    output_accel = self.terminal_stop_release.update(
      lead, radarState.leadTwo, CS.vEgo, output_accel, self.last_output_accel,
      radar_stamp, observation_time,
      enabled=self._stop_assist_allowed(terminal_stop_ready, active, holding, CS, long_plan,
                                        (LongCtrlState.pid,)),
      dt=DT_CTRL, planned=feedforward, acceleration=CS.aEgo)
    # KYD: A stopped radar lead may remain visible while cruise wins the first MPC node.
    # Only the final taper can use this path. PID release still requires lead0.
    cruise_cushion = (str(long_plan.longitudinalPlanSource) == 'cruise' and lead.present and
                      long_plan.e2eLongActive and long_plan.hasLead and long_plan.shouldStop and
                      feedforward >= output_accel)
    output_accel = self.final_stop_cushion.update(
      lead, radarState.leadTwo, CS.vEgo, CS.standstill, output_accel, self.last_output_accel,
      radar_stamp, observation_time,
      enabled=self._stop_assist_allowed(terminal_stop_ready, active, holding, CS, long_plan,
                                        (LongCtrlState.pid, LongCtrlState.stopping), cruise_cushion),
      stopping=self.long_control_state == LongCtrlState.stopping, dt=DT_CTRL, acceleration=CS.aEgo,
      planned=feedforward, hold_accel=self.stopping_accel if self.stopping_accel < 0. else self.CP.stopAccel)
    if (terminal_stop_ready and active and self.CP.brand == 'hyundai' and not holding and
        self.long_control_state == LongCtrlState.stopping and not (lead.present or radarState.leadTwo.present) and
        long_plan.e2eLongActive and long_plan.shouldStop and long_plan.e2eStopRoom > 0. and
        not long_plan.fcw and not CS.standstill and CS.e2eRequested and CS.canValid and
        feedforward >= output_accel and
        0. <= observation_time - radar_stamp <= .2 and 0. <= t_since_plan < .15 and
        not (CS.gasPressed or CS.brakePressed or CS.steeringPressed or CS.leftBlinker or CS.rightBlinker)):
      output_accel = signal_stop_cushion(output_accel, self.last_output_accel, CS.vEgo,
                                         long_plan.e2eStopRoom, DT_CTRL)
    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel, feedforward, target_jerk

  def _near_stationary_lead(self, car_state, lead):
    return (self.CP.brand == "hyundai" and lead.present and
            0.0 < lead.dRel < 4.0 and abs(lead.vLead) < 0.3 and 0.0 <= car_state.vEgo < 0.25)

  def _accel_for_phase(self, car_state, lead, holding, close_lead, target_speed, feedforward):
    phase = self.long_control_state
    if phase in (LongCtrlState.off, LongCtrlState.stopping, LongCtrlState.starting):
      if phase == LongCtrlState.stopping:
        command = self._stopping_command(car_state, lead, holding, close_lead, feedforward)
      else:
        command = self.CP.startAccel if phase == LongCtrlState.starting else 0.
      self.reset()
      return command

    error = feedforward - car_state.aEgo if self.use_accel_pid else target_speed - car_state.vEgo
    return self.pid.update(error, speed=car_state.vEgo, feedforward=feedforward)

  def _stop_assist_allowed(self, ready, active, holding, state, plan, phases, cruise_cushion=False):
    # KYD: stop release and cushioning share the same eligibility checks and differ by phase.
    return (ready and active and self.CP.brand == "hyundai" and self.long_control_state in phases and
            not holding and not plan.fcw and plan.xState == 0 and (cruise_cushion or str(plan.longitudinalPlanSource) == "lead0") and
            not (state.gasPressed or state.brakePressed or state.steeringPressed or state.leftBlinker or state.rightBlinker))

  def _refresh_live_tuning(self):
    # KYD: read live gains halfway through the stop-acceleration refresh cycle.
    self.readParamCount += 1
    if self.readParamCount >= 100:
      self.readParamCount = 0
      self.stopping_accel = self.params.get("StoppingStateAccelMps2")
    elif self.readParamCount == 50:
      if len(self.CP.longitudinalTuning.kpBP) == 1 and len(self.CP.longitudinalTuning.kiBP) == 1:
        longitudinalTuningKpV = self.params.get("LongitudinalSpeedKp")
        longitudinalTuningKiV = self.params.get("LongitudinalSpeedKi")
        self.pid._k_p = (self.CP.longitudinalTuning.kpBP, [longitudinalTuningKpV])
        self.pid._k_i = (self.CP.longitudinalTuning.kiBP, [longitudinalTuningKiV])

  def _stopping_command(self, car_state, lead, holding, close_stationary_lead, plan_accel):
    # KYD: lower the braking rate during the final crawl while preserving standstill hold.
    previous = self.CP.stopAccel if holding else self.last_output_accel
    brake_limit = self.stopping_accel if self.stopping_accel < 0.0 else self.CP.stopAccel
    if not previous > brake_limit:
      return previous

    command = min(previous, 0.0)
    decel_rate = self.CP.stoppingDecelRate
    if close_stationary_lead and not holding:
      closing_speed = max(car_state.vEgo, -lead.vRel)
      safe_gap = 2.2 + 0.3 * closing_speed + closing_speed ** 2
      if lead.dRel > safe_gap and plan_accel >= command and command <= -0.5:
        decel_rate = min(decel_rate, 0.4)
        if car_state.vEgo > 0.015:
          settle_limit = max(brake_limit, min(-0.5, plan_accel))
          return min(settle_limit, command + decel_rate * DT_CTRL)
    return command - decel_rate * DT_CTRL
