"""Road geometry: a closed loop of straights and arcs with several lanes (stdlib only).

Frenet coordinates: s = distance along the centerline, d = lateral offset, + = left.
World frame matches Isaac Sim: x/y ground plane, z up, yaw counter-clockwise from +x.
"""
import bisect
import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

LANE_WIDTH = 3.7


@dataclass(frozen=True)
class Segment:
  length: float
  radius: float = math.inf  # signed: > 0 turns left, < 0 turns right, inf = straight


def stadium(straight: float = 500., radius: float = 400.) -> List[Segment]:
  """Two straights joined by two 180 deg left turns (counter-clockwise loop)."""
  half_turn = math.pi * radius
  return [Segment(straight), Segment(half_turn, radius), Segment(straight), Segment(half_turn, radius)]


def scenic(radius_small: float = 250.) -> List[Segment]:
  """Loop with S-bends: exercises left and right curves of different radius.

  Built from two identical halves that each turn 180 deg, so the loop closes by symmetry.
  """
  r = radius_small
  half = [
    Segment(400.), Segment(math.pi / 2 * 500., 500.), Segment(200.),
    Segment(math.pi / 4 * r, -r), Segment(math.pi / 4 * r, r),         # S-bend: right then left
    Segment(200.), Segment(math.pi / 2 * 500., 500.),
  ]
  return half + half


class Road:
  def __init__(self, segments: Sequence[Segment], num_lanes: int = 3, lane_width: float = LANE_WIDTH,
               ds: float = 1.0):
    self.num_lanes = num_lanes
    self.lane_width = lane_width
    self.ds = ds
    self.s: List[float] = [0.]
    self.x: List[float] = [0.]
    self.y: List[float] = [0.]
    self.yaw: List[float] = [0.]
    self.curv: List[float] = []
    x = y = yaw = s = 0.
    for seg in segments:
      n = max(1, int(round(seg.length / ds)))
      step = seg.length / n
      k = 0. if math.isinf(seg.radius) else 1. / seg.radius
      for _ in range(n):
        self.curv.append(k)
        if k == 0.:
          x += step * math.cos(yaw)
          y += step * math.sin(yaw)
        else:  # exact arc
          dyaw = step * k
          x += (math.sin(yaw + dyaw) - math.sin(yaw)) / k
          y += (math.cos(yaw) - math.cos(yaw + dyaw)) / k
          yaw += dyaw
        s += step
        self.s.append(s)
        self.x.append(x)
        self.y.append(y)
        self.yaw.append(yaw)
    self.curv.append(self.curv[-1] if self.curv else 0.)
    self.length = s
    self.closure_error = math.hypot(x - self.x[0], y - self.y[0])

  # --- lanes -----------------------------------------------------------------
  def lane_center(self, lane: int) -> float:
    """Lateral offset of lane `lane` (0 = rightmost)."""
    return (lane - (self.num_lanes - 1) / 2.) * self.lane_width

  @property
  def half_width(self) -> float:
    return self.num_lanes * self.lane_width / 2.

  # --- Frenet <-> world --------------------------------------------------------
  def _index(self, s: float) -> Tuple[int, float]:
    s %= self.length
    i = min(bisect.bisect_right(self.s, s) - 1, len(self.s) - 2)
    return i, (s - self.s[i]) / (self.s[i + 1] - self.s[i])

  def centerline(self, s: float) -> Tuple[float, float, float]:
    i, f = self._index(s)
    x = self.x[i] + f * (self.x[i + 1] - self.x[i])
    y = self.y[i] + f * (self.y[i + 1] - self.y[i])
    yaw = self.yaw[i] + f * (self.yaw[i + 1] - self.yaw[i])
    return x, y, yaw

  def curvature(self, s: float) -> float:
    i, _ = self._index(s)
    return self.curv[i]

  def pose(self, s: float, d: float) -> Tuple[float, float, float]:
    x, y, yaw = self.centerline(s)
    return x - d * math.sin(yaw), y + d * math.cos(yaw), yaw

  def project(self, x: float, y: float, s_hint: float, window: float = 30.) -> Tuple[float, float, float]:
    """World point -> (s, d, centerline yaw), searching near s_hint."""
    n = len(self.s) - 1
    i0 = int((s_hint % self.length) / self.ds)
    w = int(window / self.ds)
    best_i, best_d2 = i0, math.inf
    for k in range(i0 - w, i0 + w + 1):
      i = k % n
      d2 = (self.x[i] - x) ** 2 + (self.y[i] - y) ** 2
      if d2 < best_d2:
        best_i, best_d2 = i, d2
    i = best_i
    yaw = self.yaw[i]
    dx, dy = x - self.x[i], y - self.y[i]
    along = dx * math.cos(yaw) + dy * math.sin(yaw)
    lateral = -dx * math.sin(yaw) + dy * math.cos(yaw)
    s = (self.s[i] + along) % self.length
    return s, lateral, self.centerline(s)[2]


def wrap_angle(a: float) -> float:
  return (a + math.pi) % (2 * math.pi) - math.pi
