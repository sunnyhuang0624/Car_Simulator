#!/usr/bin/env python3
import math
import unittest

from carsim.protocol import RoadCommand, RoadState
from carsim.road import Road, scenic, stadium
from carsim.scenarios import interp
from carsim.vehicle import Vehicle
from carsim.world import World


class TestRoad(unittest.TestCase):
  def test_tracks_close(self):
    for segs in (stadium(), scenic()):
      r = Road(segs)
      self.assertLess(r.closure_error, 0.5)
      self.assertAlmostEqual(r.yaw[-1] % (2 * math.pi), 0., delta=1e-6)

  def test_project_inverts_pose(self):
    r = Road(scenic())
    for s in (10., 777., 1500., r.length - 5.):
      for d in (-3.7, 0., 2.0):
        x, y, _ = r.pose(s, d)
        s2, d2, _ = r.project(x, y, s + 3.)
        self.assertAlmostEqual((s2 - s + r.length / 2) % r.length - r.length / 2, 0., delta=0.05)
        self.assertAlmostEqual(d2, d, delta=0.05)

  def test_lanes(self):
    r = Road(stadium(), num_lanes=3)
    self.assertEqual([r.lane_center(i) for i in range(3)], [-3.7, 0., 3.7])


class TestVehicle(unittest.TestCase):
  def test_accel_and_drag(self):
    v = Vehicle()
    for _ in range(1000):
      v.step(2.0, 0., 0.01)
    self.assertGreater(v.v, 15.)
    for _ in range(2000):
      v.step(-3.0, 0., 0.01)
    self.assertEqual(v.v, 0.)  # stops, never reverses

  def test_steady_state_turn(self):
    v = Vehicle()
    v.reset(0., 0., 0., 20.)
    for _ in range(500):
      v.step(v.p.rolling + v.p.drag_coeff * v.v ** 2, 45., 0.01)
    delta = math.radians(45.) / v.p.steer_ratio
    expected = 20. * delta / (v.p.wheelbase + v.p.understeer_grad * 20. ** 2)
    self.assertAlmostEqual(v.yaw_rate, expected, delta=1e-3)
    self.assertGreater(v.yaw_rate, 0.)  # positive wheel angle turns left


class TestProtocol(unittest.TestCase):
  def test_roundtrip(self):
    s = RoadState(seq=3, sim_time=1., scenario_time=2., speed=20., lane_offset=-0.3, lead_gap=33., collision=1,
                  camera_frame_id=9)
    s2 = RoadState.unpack(s.pack())
    self.assertEqual((s2.seq, s2.collision, s2.camera_frame_id), (3, 1, 9))
    self.assertAlmostEqual(s2.lane_offset, -0.3, places=5)
    self.assertAlmostEqual(s2.lead_gap, 33., places=5)
    c = RoadCommand.unpack(RoadCommand(1, -2.5, 30., 1).pack())
    self.assertEqual((c.seq, c.accel, c.steer_deg, c.flags), (1, -2.5, 30., 1))

  def test_interp(self):
    self.assertEqual(interp([(0, 0), (10, 10)], 5), 5)
    self.assertEqual(interp([(0, 0), (10, 10)], 50), 10)


class TestWorld(unittest.TestCase):
  def test_reference_controller_drives_traffic_scenario(self):
    """A simple pure-pursuit + gap controller must complete the scenario: proves the scenario is drivable
    and the world bookkeeping (lane offset, lead gap, collisions) is consistent."""
    w = World("traffic", "scenic")
    p = w.ego.p
    dt, v_set = 0.01, 25.
    max_offset, min_gap = 0., math.inf
    for i in range(int(200 / dt)):
      st = w.state(i, -1)
      # lateral: pure pursuit on the ego lane
      look = max(8., 1.0 * st.speed)
      lane_d = w.road.lane_center(w.scenario.ego_lane)
      tx, ty, _ = w.road.pose(w.ego_s + look, lane_d)
      alpha = math.atan2(ty - w.ego.y, tx - w.ego.x) - w.ego.yaw
      curv = 2 * math.sin(alpha) / look
      steer = math.degrees(curv * (p.wheelbase + p.understeer_grad * st.speed ** 2)) * p.steer_ratio
      # longitudinal: cruise or keep a time gap
      a = 0.5 * (v_set - st.speed)
      if st.lead_gap >= 0.:
        desired = 5. + 1.8 * st.speed
        a = min(a, 0.25 * (st.lead_gap - desired) + 0.8 * (st.lead_speed - st.speed))
      w.step(max(-6., min(2., a)), steer, engaged=True, dt=dt)
      if st.scenario_time > 30.:
        max_offset = max(max_offset, abs(st.lane_offset))
      if st.lead_gap >= 0.:
        min_gap = min(min_gap, st.lead_gap)
      self.assertFalse(w.collision, f"collision at t={st.scenario_time:.1f}")
    self.assertLess(max_offset, 0.5)
    self.assertGreater(min_gap, 2.)
    self.assertGreater(w.distance, 2500.)


if __name__ == "__main__":
  unittest.main()
