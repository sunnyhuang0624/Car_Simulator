"""Scripted traffic for control tests (stdlib only).

Each traffic car follows the road in Frenet coordinates. Speed and lane are given as
keyframes over scenario time t (s), which starts when openpilot first engages, so tests
are repeatable no matter how long openpilot takes to start.
"""
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from carsim.road import Road

Keys = Sequence[Tuple[float, float]]  # (t, value)


def interp(keys: Keys, t: float) -> float:
  if t <= keys[0][0]:
    return keys[0][1]
  for (t0, v0), (t1, v1) in zip(keys, keys[1:]):
    if t <= t1:
      return v0 + (v1 - v0) * (t - t0) / (t1 - t0)
  return keys[-1][1]


@dataclass
class TrafficCar:
  name: str
  s0: float                       # start position relative to ego start (m along road)
  speed: Keys                     # (t, m/s)
  lane: Keys                      # (t, lane index, may be fractional during a lane change)
  color: Tuple[float, float, float] = (0.7, 0.1, 0.1)
  s: float = field(init=False, default=0.)

  def reset(self, ego_s0: float):
    self.s = ego_s0 + self.s0

  def step(self, t: float, dt: float):
    self.s += interp(self.speed, t) * dt

  def frenet(self, road: Road, t: float) -> Tuple[float, float]:
    return self.s, road.lane_center(0) + interp(self.lane, t) * road.lane_width


@dataclass
class Scenario:
  name: str
  description: str
  ego_lane: int
  cars: List[TrafficCar]
  cruise_kph: float = 90.


def _lane_change(t0: float, from_lane: float, to_lane: float, duration: float = 4.) -> Keys:
  return [(0., from_lane), (t0, from_lane), (t0 + duration, to_lane)]


def make_scenarios() -> Dict[str, Scenario]:
  ego_lane = 1  # middle of 3 lanes
  lead = TrafficCar("lead", 45., speed=[(0., 0.), (8., 0.), (20., 20.), (70., 20.), (74., 6.), (90., 6.),
                                        (100., 22.), (300., 22.)],
                    lane=[(0., ego_lane)], color=(0.8, 0.1, 0.1))
  side = [
    TrafficCar("left_1", 20., speed=[(0., 0.), (5., 0.), (18., 24.)], lane=[(0., 2)], color=(0.1, 0.3, 0.8)),
    TrafficCar("left_2", -60., speed=[(0., 0.), (5., 0.), (20., 27.)], lane=[(0., 2)], color=(0.9, 0.9, 0.9)),
    TrafficCar("right_1", 80., speed=[(0., 0.), (6., 0.), (20., 17.)], lane=[(0., 0)], color=(0.2, 0.6, 0.2)),
    TrafficCar("right_2", -30., speed=[(0., 0.), (6., 0.), (22., 19.)], lane=[(0., 0)], color=(0.9, 0.7, 0.1)),
  ]
  cut_in = TrafficCar("cut_in", -40., speed=[(0., 0.), (5., 0.), (25., 24.), (120., 24.), (130., 18.)],
                      lane=_lane_change(118., 2, ego_lane), color=(0.5, 0.2, 0.6))
  return {
    "empty": Scenario("empty", "No traffic: lane keeping on curves at the set speed.", ego_lane, []),
    "lead": Scenario("lead", "Lead car pulls away, cruises at 20 m/s, brakes to 6 m/s at t=70 s, resumes.",
                     ego_lane, [lead]),
    "traffic": Scenario("traffic", "Lead car as in 'lead' + side traffic + a cut-in from the left at t=118 s.",
                        ego_lane, [lead, *side, cut_in]),
  }


def lead_of(road: Road, ego_s: float, ego_d: float, cars: List[TrafficCar], t: float,
            car_length: float = 4.6) -> Optional[Tuple[TrafficCar, float, float]]:
  """Closest car ahead in the ego lane: (car, bumper gap m, its lateral offset)."""
  best = None
  for c in cars:
    s, d = c.frenet(road, t)
    ds = (s - ego_s) % road.length
    if ds > road.length / 2:
      continue
    if abs(d - ego_d) < road.lane_width * 0.6:
      gap = ds - car_length
      if best is None or gap < best[1]:
        best = (c, gap, d)
  return best


def collides(road: Road, ego_s: float, ego_d: float, cars: List[TrafficCar], t: float,
             length: float = 4.6, width: float = 1.8) -> Optional[str]:
  for c in cars:
    s, d = c.frenet(road, t)
    ds = (s - ego_s + road.length / 2) % road.length - road.length / 2
    if abs(ds) < length and abs(d - ego_d) < width:
      return c.name
  return None


def speed_of(c: TrafficCar, t: float) -> float:
  return interp(c.speed, t)

