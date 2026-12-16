"""Select a temporary following profile without changing the driver's GAP setting."""
import math

from openpilot.cereal import log


class E2EAutoGap:
  def __init__(self):
    self.reset()

  def reset(self):
    self.level = 0
    self.track = None
    self.last_stamp = None
    self.stable_since = None

  def select(self, sm, enabled, inhibit):
    selected = sm['selfdriveState'].personality
    profiles = log.LongitudinalPersonality
    if not enabled or selected != profiles.moreRelaxed:
      self.reset()
      return selected

    cs = sm['carState']
    lead = sm['radarState'].leadOne
    stamp = sm.logMonoTime['radarState'] * 1e-9
    speed = cs.vEgo
    interrupted = (self.last_stamp is None or not 0. <= stamp - self.last_stamp <= .2 or
                   self.track != lead.radarTrackId)
    self.last_stamp, self.track = stamp, lead.radarTrackId
    brake_light = (sm.valid.get('leadBrakeObservation', False) and sm['leadBrakeObservation'].braking and
                   0. <= stamp - sm['leadBrakeObservation'].frameMonoTime * 1e-9 <= .3)
    # Never shorten for an unconfirmed lead, a cut-in, or a closing/braking lead.
    cautious = (interrupted or inhibit or brake_light or cs.standstill or cs.leftBlinker or cs.rightBlinker or
                not lead.present or not lead.radar or lead.radarTrackId < 0 or
                not all(math.isfinite(x) for x in (speed, cs.aEgo, lead.dRel, lead.vRel, lead.aLeadK, lead.vLead)) or
                speed < 1. or cs.aEgo < -.2 or lead.vLead < 1. or lead.aLeadK < -.3 or
                lead.vRel < -.5 or lead.dRel < 3. + .9 * speed)
    # Hysteresis at the two speed boundaries. A shorter profile requires
    # two seconds of continuous observations per step, independent of loop rate.
    kph = speed * 3.6
    if cautious or kph >= (45. if self.level == 3 else 50.):
      target = 3
    elif kph < (20. if self.level == 1 else 15.) and abs(lead.vRel) < .3 and abs(lead.aLeadK) < .2:
      target = 1
    else:
      target = 2

    if target >= self.level:
      self.level = target
      self.stable_since = None
    elif self.stable_since is None:
      self.stable_since = stamp
    elif stamp - self.stable_since >= 2.:
      self.level -= 1
      self.stable_since = None
    return (profiles.aggressive, profiles.standard, profiles.relaxed)[self.level - 1]
