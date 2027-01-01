"""Distance-based speed profile for a speed bump."""
import math


class BumpApproach:
  ENTRY_FRACTION = .25

  def __init__(self):
    self.states = {}

  def update(self, now, distance, target, speed, decel, settle_time, response_time, channel, cruise_speed=None):
    valid = all(math.isfinite(v) for v in (now, distance, target, speed, decel, settle_time, response_time))
    if not valid or distance < 0. or not 0. < target <= 80. or not 0. <= speed <= 250. or decel <= 0.:
      self.states.pop(channel, None)
      return 250.

    previous = self.states.get(channel)
    same_bump = previous is not None and 0. <= now - previous[0] <= 1. and distance - previous[1] <= 20.
    prior_cap = previous[3] if same_bump else 250.
    current_speed = speed / 3.6
    cruise_speed = cruise_speed if cruise_speed is not None and math.isfinite(cruise_speed) and 0. < cruise_speed <= 250. else speed
    reference_speed = max(target, speed, cruise_speed) / 3.6
    entry_speed = previous[2] if prior_cap < 250. else reference_speed
    crossing_speed = target / 3.6
    # KYD: integrate a ramp in braking strength over the distance to the settling point.
    reserve = previous[4] if prior_cap < 250. else crossing_speed * settle_time + entry_speed * response_time
    room = max(0., distance - reserve)
    speed_squared_delta = max(0., entry_speed**2 - crossing_speed**2)
    braking_span = previous[5] if prior_cap < 250. else speed_squared_delta / (decel * (1. + self.ENTRY_FRACTION))
    if prior_cap == 250. and room < braking_span:
      # Fit a shorter approach when first reported late. Use the actual speed
      # to decide whether there is still enough road to ease into braking.
      minimum_room = max(0., current_speed**2 - crossing_speed**2) / (2. * decel)
      after_response = distance - current_speed * response_time
      current_span = 2. * minimum_room / (1. + self.ENTRY_FRACTION)
      if room < minimum_room <= after_response:
        reserve = max(current_speed * response_time, distance - minimum_room)
        room = max(0., distance - reserve)
      if 0. < room <= current_span and after_response >= minimum_room:
        entry_speed = current_speed
        speed_squared_delta = current_speed**2 - crossing_speed**2
        braking_span = min(room, speed_squared_delta / (decel * (1. + self.ENTRY_FRACTION)))

    if room <= 0.:
      cap = target
    elif prior_cap == 250. and room < braking_span and (
      distance - current_speed * response_time < max(0., current_speed**2 - crossing_speed**2) / (2. * decel)
    ):
      cap = target
    elif braking_span <= 0. or room > braking_span:
      cap = prior_cap
    else:
      # The integrated ceiling reaches the crossing speed without a step at entry.
      mean_decel = speed_squared_delta / (2. * braking_span)
      initial_decel = max(2. * mean_decel - decel, decel * self.ENTRY_FRACTION)
      final_decel = 2. * mean_decel - initial_decel
      energy = (2. * final_decel - (final_decel - initial_decel) * room / braking_span) * room
      cap = math.sqrt(crossing_speed**2 + energy) * 3.6
      cap = max(target, min(prior_cap, cap))
    # A turn onto the reviewed street can leave us at crossing speed
    # well before the normal braking ramp. Avoid accelerating back up.
    if channel == 'reviewed' and distance <= 75.:
      cap = min(cap, target if speed <= target+2. else speed)
    self.states[channel] = (now, distance, entry_speed, cap, reserve, braking_span)
    return cap
