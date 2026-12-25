"""Road camera parameters (stdlib only, shared by the Isaac process and the bridge)."""
from dataclasses import dataclass


@dataclass
class CameraParams:
  # openpilot always receives 1928x1208 NV12; the sim renders smaller and the bridge upscales.
  out_width: int = 1928
  out_height: int = 1208
  render_width: int = 964
  render_height: int = 604
  horizontal_fov_deg: float = 120.  # wide road camera, as in openpilot's CARLA bridge
  fps: float = 20.


DEFAULT_CAMERA = CameraParams()
