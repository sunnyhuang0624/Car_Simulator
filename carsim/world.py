"""The road world without rendering: road + ego vehicle + scripted traffic (stdlib only).

Used by the Isaac renderer (isaac/road_sim.py) and by the unit tests.
"""
import csv
import math
from typing import Optional

from carsim.protocol import RoadState
from carsim.road import Road, scenic, stadium, wrap_angle
from carsim.scenarios import Scenario, collides, lead_of, make_scenarios, speed_of
from carsim.vehicle import Vehicle, VehicleParams

TRACKS = {"stadium": stadium, "scenic": scenic}


class World:
  def __init__(self, scenario: str = "traffic", track: str = "scenic", log_path: Optional[str] = None):
    self.road = Road(TRACKS[track]())
    self.scenario: Scenario = make_scenarios()[scenario]
    self.ego = Vehicle(VehicleParams())
    self.ego_s0 = 20.
    self.log_path = log_path
    self._log = None
    self.reset()

  def reset(self):
    d = self.road.lane_center(self.scenario.ego_lane)
    x, y, yaw = self.road.pose(self.ego_s0, d)
    self.ego.reset(x, y, yaw, 0.)
    self.ego_s, self.ego_d, self.heading_err = self.ego_s0, d, 0.
    for c in self.scenario.cars:
      c.reset(self.ego_s0)
    self.sim_time = 0.
    self.scenario_time = -1.
    self.collision: Optional[str] = None
    self.distance = 0.

  def step(self, accel: float, steer_deg: float, engaged: bool, dt: float):
    if engaged and self.scenario_time < 0.:
      self.scenario_time = 0.
    if self.scenario_time >= 0.:
      for c in self.scenario.cars:
        c.step(self.scenario_time, dt)
      self.scenario_time += dt
    self.ego.step(accel, steer_deg, dt)
    self.sim_time += dt
    self.distance += self.ego.v * dt
    self.ego_s, self.ego_d, road_yaw = self.road.project(self.ego.x, self.ego.y, self.ego_s)
    self.heading_err = wrap_angle(self.ego.yaw - road_yaw)
    hit = collides(self.road, self.ego_s, self.ego_d, self.scenario.cars, max(self.scenario_time, 0.))
    if hit and not self.collision:
      print(f"COLLISION with {hit} at t={self.scenario_time:.1f}s")
    self.collision = hit

  def traffic_poses(self):
    t = max(self.scenario_time, 0.)
    for c in self.scenario.cars:
      s, d = c.frenet(self.road, t)
      yield c, self.road.pose(s, d)

  def state(self, seq: int, camera_frame_id: int) -> RoadState:
    t = max(self.scenario_time, 0.)
    lane_d = self.road.lane_center(self.scenario.ego_lane)
    lead = lead_of(self.road, self.ego_s, self.ego_d, self.scenario.cars, t)
    e = self.ego
    return RoadState(
      seq=seq, sim_time=self.sim_time, scenario_time=self.scenario_time,
      speed=e.v, steer_deg=e.steer_deg, yaw_rate=e.yaw_rate, a_long=e.a_long, a_lat=e.a_lat,
      x=e.x, y=e.y, yaw=e.yaw, lane_offset=self.ego_d - lane_d, heading_error=self.heading_err,
      lead_gap=lead[1] if lead else -1., lead_speed=speed_of(lead[0], t) if lead else 0.,
      collision=1 if self.collision else 0, camera_frame_id=camera_frame_id,
    )

  # --- CSV log for evaluating the controller -----------------------------------------
  LOG_FIELDS = ["sim_time", "scenario_time", "speed", "accel_cmd", "a_long", "steer_cmd", "steer_deg",
                "lane_offset", "heading_error_deg", "road_curvature", "lead_gap", "lead_speed", "engaged",
                "collision"]

  def log(self, accel_cmd: float, steer_cmd: float, engaged: bool):
    if not self.log_path:
      return
    if self._log is None:
      self._log_file = open(self.log_path, "w", newline="")
      self._log = csv.writer(self._log_file)
      self._log.writerow(self.LOG_FIELDS)
    st = self.state(0, -1)
    self._log.writerow([f"{st.sim_time:.2f}", f"{st.scenario_time:.2f}", f"{st.speed:.3f}", f"{accel_cmd:.3f}",
                        f"{st.a_long:.3f}", f"{steer_cmd:.2f}", f"{st.steer_deg:.2f}", f"{st.lane_offset:.3f}",
                        f"{math.degrees(st.heading_error):.2f}", f"{self.road.curvature(self.ego_s):.5f}",
                        f"{st.lead_gap:.2f}", f"{st.lead_speed:.2f}", int(engaged), st.collision])

  def close(self):
    if self._log is not None:
      self._log_file.close()
