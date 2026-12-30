#!/usr/bin/env python3
import math

from opendbc.car.hyundai.blinker_test import MOVING_ROAD_SAFETY_FLAG, SAFETY_FLAG, TBT_SAFETY_FLAG, overtake_signal_enabled
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.overtake_traffic import assess_traffic, OvertakeAdviceConfirmation
from openpilot.selfdrive.controls.lib.overtake_plan import OvertakePlan, OvertakeInput, observe_original_vehicle
from openpilot.selfdrive.controls.lib.overtake_signal_test import OvertakeSignalTest
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

from openpilot.selfdrive.controls.lib.lateral_planner import LateralPlanner
import openpilot.cereal.messaging as messaging

from openpilot.selfdrive.kisapilot.driving_policy import KisaLongitudinalPolicy


def log_highway_overtake_candidate(sm, last_logged, distance_limit):
  # KYD: record candidates independently of the signal and actuation paths.
  stamp = sm.logMonoTime["modelV2"] * 1e-9
  required = ("carState", "carControl", "kisaNavigation", "radarState")
  if stamp - last_logged < 1. or not sm["kisaNavigation"].naviHighway or not sm.all_checks(required):
    return last_logged
  if any(abs(stamp - sm.logMonoTime[name] * 1e-9) > .3 for name in required):
    return last_logged

  state = sm["carState"]
  control = sm["carControl"]
  front = sm["radarState"].leadOne
  ego_speed = state.vEgo * CV.MS_TO_KPH
  front_speed = front.vLead * CV.MS_TO_KPH
  cruise_speed = state.vCruise
  if not (state.canValid and control.latActive and control.longActive and front.present and front.radar):
    return last_logged
  if not (70. <= ego_speed <= cruise_speed + 5. and cruise_speed <= V_CRUISE_MAX):
    return last_logged
  if not (0. <= front_speed <= cruise_speed - 10. and 10. <= front.dRel <= distance_limit and front.modelProb >= .9):
    return last_logged
  if not math.isfinite(front.vRel):
    return last_logged

  cloudlog.event("highway_overtake_observation", speed_kph=ego_speed, cruise_kph=float(cruise_speed),
                 lead_track=int(front.radarTrackId), lead_distance_m=float(front.dRel), lead_speed_kph=front_speed,
                 closing_kph=-front.vRel * CV.MS_TO_KPH,
                 left_lane_marking=int(state.leftLaneLine), right_lane_marking=int(state.rightLaneLine),
                 left_oem_ready=bool(state.leftOemLaneChangeReady), right_oem_ready=bool(state.rightOemLaneChangeReady),
                 left_bsm=bool(state.leftBlindspot), right_bsm=bool(state.rightBlindspot),
                 left_blinker=bool(state.leftBlinker), right_blinker=bool(state.rightBlinker),
                 rear_approach_verified=False)
  return stamp


def observe_overtake_plan(sm, plan, last_logged, *, automatic_enabled=False, follow_time=1.3):
  """Evaluate prerequisites only; this function cannot request any actuation."""
  now = sm.logMonoTime['modelV2']*1e-9
  cs, cc, nav = sm['carState'], sm['carControl'], sm['kisaNavigation']
  md, lead = sm['modelV2'], sm['radarState'].leadOne
  services = ('carState','carControl','kisaNavigation','radarState','modelV2')
  fresh = sm.all_checks(services) and all(0. <= now-sm.logMonoTime[k]*1e-9 <= .3 for k in services)
  near_route = nav.xTurnInfo >= 0 and 0. <= nav.xDistToTurn <= max(500.,20.*cs.vEgo)
  override = (cs.gasPressed or cs.brakePressed or cs.steeringPressed or
              cs.leftBlinkerStalk or cs.rightBlinkerStalk or (cs.leftBlinker and cs.rightBlinker))
  # These are geometrical candidates, not a claim that an unverified white
  # marking is legally crossable. Actuation prerequisites below remain false.
  restricted = plan.restricted_left(now, cs.leftLaneLine, getattr(nav, 'leftLaneRestricted', False))
  left_lane = (not restricted and cs.leftLaneLine == 10 and md.meta.laneWidthLeft >= 2.8 and
               len(md.laneLineProbs) >= 4 and md.laneLineProbs[0] >= .7)
  right_lane = (cs.rightLaneLine == 10 and md.meta.laneWidthRight >= 2.8 and
                len(md.laneLineProbs) >= 4 and md.laneLineProbs[3] >= .7)
  change_running, change_finishing, change_completed = plan.lane_change_observation.update(
    now, int(md.meta.laneChangeState.raw), int(md.meta.laneChangeDirection.raw),
    bool(md.meta.laneChangeCrossed), fresh)
  # Corner-radar preference must not hide the original front-radar track
  # when that vehicle moves from our lead into the right-hand lane.
  radar = sm['radarState']
  right_tracks = (*radar.frontRadarLeadsRight, *radar.leadsRight)
  original_ahead, original_rear = observe_original_vehicle(plan.target_id, (lead, *radar.leadsCenter, *right_tracks))
  left_rear = plan.rear_evidence(radar.leadsLeft)
  right_rear = plan.rear_evidence(right_tracks, plan.target_id)
  return_clear = plan.target_id >= 0 and plan.return_clear(cs.vEgo, right_tracks)

  traffic = assess_traffic(
    ego_speed=float(cs.vEgo), fresh=fresh, limit_valid=bool(nav.roadLimitSpeedValid),
    road_limit=float(nav.roadLimitSpeedRaw)/3.6, set_speed=float(cs.vCruise)/3.6, lead=lead,
    center=radar.leadsCenter,
    left=(*radar.frontRadarLeadsLeft, *radar.leadsLeft),
    right=(*radar.frontRadarLeadsRight, *radar.leadsRight))
  x = OvertakeInput(
    now=now, enabled=bool(cc.latActive and cc.longActive and cs.canValid),
    highway=bool(nav.naviHighway), fresh=fresh, route_clear=not near_route,
    driver_override=override, speed=float(cs.vEgo), set_speed=float(cs.vCruise)/3.6,
    lead_id=int(lead.radarTrackId), lead_speed=float(lead.vLead), lead_distance=float(lead.dRel),
    traffic_eligible=traffic.eligible,
    lead_reliable=bool(lead.present and lead.radar and lead.modelProb >= .9),
    left_ready=bool(cs.leftOemLaneChangeReady), right_ready=bool(cs.rightOemLaneChangeReady),
    left_lane_valid=left_lane, right_lane_valid=right_lane,
    left_bsm=bool(cs.leftBlindspot), right_bsm=bool(cs.rightBlindspot),
    left_lamp=bool(cs.leftBlinker), right_lamp=bool(cs.rightBlinker),
    # Signal-path capability is separate from OEM traffic permission.
    signal_verified=automatic_enabled, signal_max_seconds=10. if automatic_enabled else 0.,
    oem_permission_valid=bool(cs.oemLaneChangeStateValid), rear_tracking_verified=False,
    original_ahead_right=original_ahead, return_corridor_clear=return_clear,
    rear_track_id=int(original_rear.radarTrackId) if original_rear is not None else -1,
    rear_gap=-float(original_rear.dRel) if original_rear is not None else 0.,
    change_running=change_running, change_finishing=change_finishing,
    change_completed=change_completed, automatic_enabled=automatic_enabled, follow_time=follow_time,
    owner=int(getattr(md.meta, 'overtakeSignalOwner', -1)),
    lane_state=int(md.meta.laneChangeState.raw), crossed=bool(md.meta.laneChangeCrossed))
  if not hasattr(plan, 'advice_confirmation'):
    plan.advice_confirmation = OvertakeAdviceConfirmation()
  # Continue a confirmed request for its original lead only, until the lane change starts.
  continuing = (plan.pass_advised and plan.phase in ('signal_left', 'enter_left') and
                not plan.running_seen and x.lead_id == plan.target_id and not x.change_running)
  horizon = OvertakeAdviceConfirmation.CONFIRM_SECONDS if automatic_enabled and not continuing else 0.
  plan.observation_distance = x.distance_limit(horizon)
  confirmed = plan.advice_confirmation.update(
    now, x.enabled and x.highway and x.fresh and not x.driver_override and x.route_clear and
    x.in_approach_window(horizon) and x.oem_permission_valid and
    x.left_ready and x.left_lane_valid and not x.left_bsm and
    (not automatic_enabled or left_rear == "tracked") and
    70./3.6 <= x.speed <= 130./3.6 and (plan.phase in ('idle', 'blocked') or continuing), x.lead_id,
    lead, radar.leadsCenter)
  plan.pass_advised = confirmed and x.slow_lead_within()
  result = plan.update(x, confirmed_seconds=plan.advice_confirmation.duration if plan.pass_advised else 0.)
  if result.phase == 'cooldown':
    plan.pass_advised = False
    plan.advice_confirmation.update(now, False, x.lead_id)
  candidate = (x.highway and x.speed >= 70./3.6 and x.lead_reliable and
               x.lead_speed <= x.set_speed-3./3.6)
  if (candidate or result.phase in ('passing', 'signal_right', 'return_right')) and now-last_logged >= 5.:
    cloudlog.event('highway_overtake_plan', phase=result.phase, reason=result.reason,
                   blocked_by=list(result.blocked_by), actuation_connected=False,
                   pass_advised=plan.pass_advised, traffic_reason=traffic.reason, ahead_gap_m=traffic.ahead_gap,
                   left_flow_faster=traffic.left_faster, right_flow_faster=traffic.right_faster,
                   road_limit_kph=float(nav.roadLimitSpeedRaw), limit_valid=bool(nav.roadLimitSpeedValid),
                   left_green=x.left_ready, right_green=x.right_ready,
                   left_geometry=left_lane, right_geometry=right_lane,
                   left_rear=left_rear, right_rear=right_rear,
                   reserved_left=restricted, return_corridor_clear=return_clear,
                   left_bsm=x.left_bsm, right_bsm=x.right_bsm,
                   oem_permission_valid=x.oem_permission_valid, signal_direction=result.signal_direction,
                   change_running=change_running, change_finishing=change_finishing,
                   change_completed=change_completed, original_ahead_right=original_ahead,
                   original_rear_track=x.rear_track_id, original_rear_gap_m=x.rear_gap,
                   original_lead=x.lead_id, lead_distance_m=x.lead_distance, follow_time_s=x.follow_time,
                   observation_m=plan.observation_distance, request_m=x.distance_limit(),
                   speed_kph=x.speed*3.6, setting_kph=x.set_speed*3.6)
    return now
  return last_logged


def update_overtake_signal_test(sm, test, enabled, supported, candidate):
  now = sm.logMonoTime['modelV2']*1e-9
  cs, cc, nav = sm['carState'], sm['carControl'], sm['kisaNavigation']
  services = ('carState', 'carControl', 'kisaNavigation', 'radarState', 'modelV2')
  fresh = sm.all_checks(services) and all(0. <= now-sm.logMonoTime[k]*1e-9 <= .3 for k in services)
  near_route = nav.xTurnInfo >= 0 and 0. <= nav.xDistToTurn <= max(500., 20.*cs.vEgo)
  meta = sm['modelV2'].meta
  phase = str(meta.laneChangeState)
  direction = str(getattr(meta, 'laneChangeDirection', 'none'))
  owner = getattr(meta, 'overtakeSignalOwner', -1)
  # The first preLaneChange frame can still have direction "none".
  holding = (test.identity is not None and test.announced and owner >= 0 and owner == test.lead_id and
             ((phase == 'preLaneChange' and direction in ('none', 'left')) or
              (phase in ('laneChangeStarting', 'laneChangeMerging', 'laneChangeFinishing') and direction == 'left')))
  eligible = ((holding or (candidate and phase == 'off')) and fresh and nav.naviHighway and not near_route and cs.canValid and
              cc.latActive and cc.longActive and 70./3.6 <= cs.vEgo <= 130./3.6 and
              str(cs.gearShifter) == 'drive' and not cs.doorOpen and not cs.seatbeltUnlatched and
              cs.blinkerStalkSupported and cs.blinkerStalkValid and
              not (cs.leftBlinkerStalk or cs.rightBlinkerStalk or cs.steeringPressed or cs.gasPressed or cs.brakePressed) and
              cs.leftLaneLine == 10 and not cs.leftBlindspot and not cs.rightBlinker)
  before = (test.reason, test.identity)
  try:
    announce = test.update(now, enabled=enabled, supported=supported, eligible=eligible,
                           candidate=candidate, lead_id=int(sm['radarState'].leadOne.radarTrackId), holding=holding,
                           lamps_off=not (cs.leftBlinker or cs.rightBlinker))
  except OSError:
    # A failed heartbeat expires at card; do not let test I/O stop planning.
    test.identity = None
    test.holding = False
    test.cooldown = now+60.
    test.reason = 'io_error'
    announce = False
  if (test.reason, test.identity) != before:
    cloudlog.event('overtake_signal_test', reason=test.reason, request_id=test.identity,
                   lamp_confirmed=test.announced, steering_requested=False, speed_requested=False)
  return announce


def main():
  # Keep planning off CPU5, which runs the higher-priority UI and display IRQs.
  # CPU4 control loops retain CTRL_HIGH priority and preempt this CTRL_LOW task.
  config_realtime_process(4, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = messaging.log_from_bytes(params.get("CarParams", block=True), car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  ldw = LaneDepartureWarning()
  longitudinal_planner = LongitudinalPlanner(CP)
  lateral_planner = LateralPlanner(CP, debug=False)

  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance', 'lateralPlan'])
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'vehicleParameters', 'radarState',
                            'modelV2', 'selfdriveState', 'kisaNavigation', 'leadBrakeObservation'],
                           poll='modelV2', ignore_avg_freq=['radarState'],
                           ignore_alive=['leadBrakeObservation'], ignore_valid=['leadBrakeObservation'])
  driving_policy = KisaLongitudinalPolicy()
  observe_overtake = CP.openpilotLongitudinalControl
  last_overtake_log = -1.
  overtake_plan = OvertakePlan()
  last_overtake_plan_log = -1.
  signal_test = OvertakeSignalTest()
  announced_owner = -1
  required_flags = SAFETY_FLAG | TBT_SAFETY_FLAG | MOVING_ROAD_SAFETY_FLAG
  signal_test_supported = observe_overtake and any(int(c.safetyParam) & required_flags == required_flags for c in CP.safetyConfigs)
  signal_test_enabled = False
  signal_test_param_time = -math.inf

  while True:
    sm.update()
    if sm.updated['modelV2']:
      lateral_planner.update(sm, driving_policy)
      lateral_planner.publish(sm, pm)
      signal_now = sm.logMonoTime['modelV2']*1e-9
      if signal_now-signal_test_param_time >= .5:
        signal_test_enabled = overtake_signal_enabled(params)
        signal_test_param_time = signal_now
      if observe_overtake:
        # Use the last completed MPC cycle, including speed-dependent and E2E AUTO gap selection.
        last_overtake_plan_log = observe_overtake_plan(
          sm, overtake_plan, last_overtake_plan_log, automatic_enabled=signal_test_enabled and signal_test_supported,
          follow_time=float(longitudinal_planner.mpc.t_follow))
        last_overtake_log = log_highway_overtake_candidate(sm, last_overtake_log, overtake_plan.observation_distance)
      longitudinal_planner.update(sm, driving_policy, overtake_plan.decision() if observe_overtake else None)
      lamp_confirmed = update_overtake_signal_test(
        sm, signal_test, signal_test_enabled, signal_test_supported, overtake_plan.pass_advised)
      meta = sm['modelV2'].meta
      countdown = 0
      if meta.laneChangeState == 'off':
        announced_owner = -1
        if observe_overtake:
          countdown = overtake_plan.advice_confirmation.countdown
      # Announce only an observed automatic left start, never a candidate or lamp check.
      owner = meta.overtakeSignalOwner
      longitudinal_planner.overtake_announce = bool(
        sm.valid['modelV2'] and owner >= 0 and owner != announced_owner and
        meta.laneChangeState == 'laneChangeStarting' and meta.laneChangeDirection == 'left')
      if longitudinal_planner.overtake_announce:
        announced_owner = owner
      lamp_lead = signal_test.confirmed_lead if signal_test.identity is not None else -1
      longitudinal_planner.publish(sm, pm, driving_policy, overtake_lamp_lead=lamp_lead,
                                   countdown=countdown, lamp_confirmed=lamp_confirmed)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks()
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
