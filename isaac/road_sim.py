"""Road + traffic simulator on Isaac Sim 5.x for testing openpilot car control.
Run with run_isaac.sh. Pair with bridge.py + launch_openpilot.sh.

Isaac renders the scene and the windshield camera. The world itself (road, ego vehicle
model, scripted traffic) is carsim/world.py, stepped here at 100 Hz in real time.
"""
import argparse
import math
import os
import sys
import time

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.append(REPO_ROOT)  # append, so nothing here shadows Isaac's own modules

from carsim.camera import DEFAULT_CAMERA  # noqa: E402
from carsim.scenarios import make_scenarios  # noqa: E402
from carsim.world import TRACKS  # noqa: E402

parser = argparse.ArgumentParser(description="openpilot road simulator (Isaac Sim)")
parser.add_argument("--headless", action="store_true")
parser.add_argument("--scenario", default="traffic", choices=sorted(make_scenarios()))
parser.add_argument("--track", default="scenic", choices=sorted(TRACKS))
parser.add_argument("--log", default=None, help="CSV log path (default: car_sim_<scenario>_<time>.csv here)")
parser.add_argument("--no_log", action="store_true")
parser.add_argument("--render_scale", type=float, default=0.5, help="camera render size vs 1928x1208")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": args.headless, "width": 1280, "height": 720})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World as IsaacWorld  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from isaacsim.sensors.camera import Camera  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

from road_scene import CarModel, add_lighting, build_road, build_scenery  # noqa: E402
from carsim.protocol import FLAG_ENGAGED, FLAG_RESET, RoadCommand, camera_shm, sim_endpoint  # noqa: E402
from carsim.world import World  # noqa: E402

STATE_HZ = 100
SUBSTEPS = 5
CAM_DIV = 5            # render every 5th state tick -> 20 Hz
LOG_DIV = 10           # 10 Hz CSV
CAMERA_POS = (0.75, 0., 1.22)  # windshield mount, m from the car centre at ground level


class RoadSim:
  def __init__(self):
    log = None
    if not args.no_log:
      log = args.log or os.path.join(os.getcwd(), f"car_sim_{args.scenario}_{time.strftime('%Y%m%d-%H%M%S')}.csv")
    self.world = World(args.scenario, args.track, log)
    print(f"scenario '{args.scenario}': {self.world.scenario.description}")
    print(f"track '{args.track}': {self.world.road.length:.0f} m loop" + (f", log -> {log}" if log else ""))

    self.isaac = IsaacWorld(stage_units_in_meters=1.0, physics_dt=1. / STATE_HZ, rendering_dt=1. / STATE_HZ)
    stage = omni.usd.get_context().get_stage()
    add_lighting(stage)
    build_road(stage, self.world.road)
    build_scenery(stage, self.world.road)
    self.ego_model = CarModel(stage, "/World/Ego", (0.12, 0.12, 0.14), hood_top=0.78, matte=True)
    self.traffic_models = {c.name: CarModel(stage, f"/World/Traffic/{c.name}", c.color)
                           for c in self.world.scenario.cars}

    cam = DEFAULT_CAMERA
    self.w, self.h = int(cam.out_width * args.render_scale), int(cam.out_height * args.render_scale)
    path = "/World/Ego/windshield_camera"
    # Camera class "world" axes: +X forward, +Z up -> identity looks along the car's +X.
    self.camera = Camera(prim_path=path, resolution=(self.w, self.h), translation=np.array(CAMERA_POS),
                         orientation=np.array([1., 0., 0., 0.]))
    ucam = UsdGeom.Camera(stage.GetPrimAtPath(path))
    h_ap = 20.955
    ucam.GetHorizontalApertureAttr().Set(h_ap)
    ucam.GetVerticalApertureAttr().Set(h_ap * self.h / self.w)
    ucam.GetFocalLengthAttr().Set(h_ap / (2. * math.tan(math.radians(cam.horizontal_fov_deg) / 2.)))
    ucam.GetClippingRangeAttr().Set(Gf.Vec2f(0.1, 2000.))

    self.isaac.reset()
    self.camera.initialize()
    self.shm = camera_shm(self.w, self.h, create=True)
    self.ep = sim_endpoint()
    self.cmd = RoadCommand()
    self.seq = self.frame_id = 0
    self.update_poses()

  def update_poses(self):
    e = self.world.ego
    self.ego_model.set_pose(e.x, e.y, e.yaw)
    for c, (x, y, yaw) in self.world.traffic_poses():
      self.traffic_models[c.name].set_pose(x, y, yaw)
    if not args.headless:  # chase view
      back = 14.
      set_camera_view(eye=[e.x - back * math.cos(e.yaw), e.y - back * math.sin(e.yaw), 5.5],
                      target=[e.x + 10 * math.cos(e.yaw), e.y + 10 * math.sin(e.yaw), 1.0])

  def publish_camera(self):
    rgba = self.camera.get_rgba()
    if rgba is None or rgba.ndim != 3 or rgba.size == 0:
      return
    self.shm.write(np.ascontiguousarray(rgba[..., :3]).tobytes(), self.frame_id, self.world.sim_time)
    self.frame_id += 1

  def run(self):
    print(f"road sim: state {STATE_HZ} Hz, camera {STATE_HZ // CAM_DIV} Hz at {self.w}x{self.h}")
    dt = 1. / STATE_HZ
    next_t = time.monotonic()
    last_print = 0.
    while simulation_app.is_running():
      for raw in self.ep.recv_all():
        c = RoadCommand.unpack(raw)
        if c is not None:
          self.cmd = c
          if c.flags & FLAG_RESET:
            self.world.reset()
      engaged = bool(self.cmd.flags & FLAG_ENGAGED)

      for _ in range(SUBSTEPS):
        self.world.step(self.cmd.accel, self.cmd.steer_deg, engaged, dt / SUBSTEPS)
      if self.seq % LOG_DIV == 0:
        self.world.log(self.cmd.accel, self.cmd.steer_deg, engaged)

      render = self.seq % CAM_DIV == 0
      if render:
        self.update_poses()
      self.isaac.step(render=render)
      if render:
        self.publish_camera()

      st = self.world.state(self.seq, self.frame_id - 1)
      self.ep.send(st.pack())
      self.seq += 1

      if time.monotonic() - last_print > 1.:
        last_print = time.monotonic()
        lead = f"lead {st.lead_gap:5.1f}m@{st.lead_speed:4.1f}" if st.lead_gap >= 0 else "no lead     "
        print(f"t={st.scenario_time:6.1f}s v={st.speed:5.2f}m/s lane_off={st.lane_offset:+5.2f}m "
              f"steer={st.steer_deg:+6.1f}deg {lead} cmd=({self.cmd.accel:+4.2f},{self.cmd.steer_deg:+6.1f}) "
              + ("ENGAGED" if engaged else "disengaged") + (" COLLISION" if st.collision else ""))

      next_t += dt
      sleep = next_t - time.monotonic()
      if sleep > 0:
        time.sleep(sleep)
      elif sleep < -0.25:
        next_t = time.monotonic()

  def close(self):
    self.world.close()
    self.ep.close()
    self.shm.close()


if __name__ == "__main__":
  sim = RoadSim()
  try:
    sim.run()
  except KeyboardInterrupt:
    pass
  finally:
    sim.close()
    simulation_app.close()
