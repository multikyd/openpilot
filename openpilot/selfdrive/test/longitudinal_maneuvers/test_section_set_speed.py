"""KYD offline set-speed experiment. No vehicle, network, params or actuator output."""

from dataclasses import dataclass
import math
import unittest


# KYD: Offsets belong exclusively to this offline experiment.
SECTION_EXTRA_KPH = {80: 3, 90: 5, 100: 7}


@dataclass(frozen=True)
class Section:
  limit: int
  length_m: float
  lead_until_m: float
  lead_kph: float


@dataclass(frozen=True)
class Result:
  return_m: float | None
  exit_average: float
  peak_kph: float
  seconds: float


def road_setting(limit, *, lanes=0, ramp=False, offset=10):
  # Scenario inputs describe the current road, never a future turn instruction.
  extra = 10 if ramp else 5 if limit == 30 and lanes == 2 else 0
  return limit + offset + extra


def scenario_target_kph(limit, average, *, age=0., valid=True, lead=None, camera=None, driver=None):
  fresh = valid and 0 <= age < 2.5 and average is not None and math.isfinite(average) and 0 < average < limit
  proposed = limit + SECTION_EXTRA_KPH.get(limit, 0) if fresh and lead is None else limit
  return min(value for value in (proposed, lead, camera, driver) if value is not None)


def simulate(section):
  # Point mass at 10 Hz with a symmetric 1 m/s^2 acceleration bound.
  # The average is total distance / total elapsed time including the lead phase.
  if not (0 < section.lead_kph <= section.limit and 0 <= section.lead_until_m < section.length_m and
          math.isfinite(section.length_m) and math.isfinite(section.limit)):
    raise ValueError("Invalid offline scenario")
  speed = section.lead_kph / 3.6
  distance = elapsed = 0.
  peak = speed
  returned = None
  was_above = False
  while distance < section.length_m:
    average = distance * 3.6 / elapsed if elapsed else None
    lead = section.lead_kph if distance < section.lead_until_m else None
    target = scenario_target_kph(section.limit, average, lead=lead)
    if was_above and target <= section.limit and returned is None:
      returned = distance
    was_above = target > section.limit
    dt = .1
    accel = max(-1., min(1., (target/3.6 - speed) / dt))
    remaining = section.length_m - distance
    if remaining <= speed*dt + .5*accel*dt**2:
      # Integrate the final fraction of a tick exactly at the section boundary.
      dt = 2*remaining / (speed + math.sqrt(speed**2 + 2*accel*remaining))
      distance = section.length_m
    else:
      distance += speed*dt + .5*accel*dt**2
    elapsed += dt
    speed += accel*dt
    peak = max(peak, speed)
  return Result(returned, 3.6*distance/elapsed, 3.6*peak, elapsed)


class TestSectionSetSpeed(unittest.TestCase):
  def test_graduated_offsets_return_at_the_limit(self):
    for limit, expected in ((80, 83), (90, 95), (100, 107), (70, 70), (110, 110)):
      with self.subTest(limit=limit):
        for avg in (limit-10., limit-.1):
          self.assertEqual(scenario_target_kph(limit, avg), expected)
        for avg in (limit, limit+.1, None, 0., -1., math.nan, math.inf):
          self.assertEqual(scenario_target_kph(limit, avg), limit)
        self.assertEqual(scenario_target_kph(limit, limit-10, age=2.5), limit)
        self.assertEqual(scenario_target_kph(limit, limit-10, valid=False), limit)

  def test_other_constraints_take_priority(self):
    self.assertEqual(scenario_target_kph(100, 90, lead=90), 90)
    self.assertEqual(scenario_target_kph(100, 90, lead=110), 100)
    self.assertEqual(scenario_target_kph(100, 90, camera=80), 80)
    self.assertEqual(scenario_target_kph(100, 90, driver=95), 95)
    self.assertEqual(scenario_target_kph(100, 90, camera=80, lead=75), 75)

  def test_road_scenarios_do_not_stack(self):
    self.assertEqual(road_setting(30), 40)
    self.assertEqual(road_setting(30, lanes=2), 45)
    self.assertEqual(road_setting(50, lanes=2), 60)
    self.assertEqual(road_setting(30, lanes=2, ramp=True), 50)
    self.assertEqual(road_setting(60, ramp=True), 80)

  def test_lead_release_and_short_remaining_distance(self):
    for limit, step in SECTION_EXTRA_KPH.items():
      full = simulate(Section(limit, 6000, 1000, limit-10))
      self.assertTrue(1000 < full.return_m < 6000)
      self.assertAlmostEqual(full.peak_kph, limit+step)
      self.assertLess(abs(full.exit_average-limit), .1)
      short = simulate(Section(limit, 5000, 4500, limit-10))
      self.assertIsNone(short.return_m)
      self.assertLess(short.exit_average, limit)


if __name__ == '__main__':
  print("limit  lead_m  extra  peak_kph  return_m  exit_avg  elapsed_s")
  for limit, step in SECTION_EXTRA_KPH.items():
    for until in (1000, 2000, 4500):
      result = simulate(Section(limit, 5000, until, limit-10))
      point = '-' if result.return_m is None else f'{result.return_m:.0f}'
      print(f'{limit:5}  {until:6}  {step:5}  {result.peak_kph:8.1f}  {point:>8}  {result.exit_average:8.3f}  {result.seconds:9.2f}')
