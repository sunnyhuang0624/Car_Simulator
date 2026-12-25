"""Wire protocol between the Isaac road sim and the openpilot bridge (stdlib only).

Transport (carsim/transport.py): UDP for state/commands, shared memory for the camera.
"""
import struct
from dataclasses import dataclass
from typing import Optional

from carsim.transport import CameraShm, UdpEndpoint  # noqa: F401  (re-exported)

STATE_PORT = 50421
CMD_PORT = 50422
CAMERA_SHM_NAME = "car_sim_cam"

FLAG_ENGAGED = 1
FLAG_RESET = 2


@dataclass
class RoadState:
  seq: int = 0
  sim_time: float = 0.
  scenario_time: float = -1.     # < 0 until openpilot first engages
  speed: float = 0.              # m/s
  steer_deg: float = 0.          # actual steering wheel angle
  yaw_rate: float = 0.           # rad/s, + = left (z up)
  a_long: float = 0.
  a_lat: float = 0.              # + = left
  x: float = 0.
  y: float = 0.
  yaw: float = 0.
  lane_offset: float = 0.        # m from ego lane center, + = left
  heading_error: float = 0.      # rad, + = pointing left of the road
  lead_gap: float = -1.          # m, < 0 = no lead
  lead_speed: float = 0.
  collision: int = 0
  camera_frame_id: int = -1

  _FMT = "<4sIdd" + "f" * 14 + "Bi"
  MAGIC = b"CRS1"

  def pack(self) -> bytes:
    return struct.pack(self._FMT, self.MAGIC, self.seq & 0xFFFFFFFF, self.sim_time, self.scenario_time,
                       self.speed, self.steer_deg, self.yaw_rate, self.a_long, self.a_lat, self.x, self.y,
                       self.yaw, self.lane_offset, self.heading_error, self.lead_gap, self.lead_speed,
                       0., 0., self.collision, self.camera_frame_id)

  @classmethod
  def unpack(cls, data: bytes) -> Optional["RoadState"]:
    if len(data) != struct.calcsize(cls._FMT):
      return None
    f = struct.unpack(cls._FMT, data)
    if f[0] != cls.MAGIC:
      return None
    return cls(f[1], f[2], f[3], *f[4:16], collision=f[18], camera_frame_id=f[19])


@dataclass
class RoadCommand:
  seq: int = 0
  accel: float = 0.              # m/s^2
  steer_deg: float = 0.          # desired steering wheel angle
  flags: int = 0

  _FMT = "<4sIffI"
  MAGIC = b"CRC1"

  def pack(self) -> bytes:
    return struct.pack(self._FMT, self.MAGIC, self.seq & 0xFFFFFFFF, self.accel, self.steer_deg, self.flags)

  @classmethod
  def unpack(cls, data: bytes) -> Optional["RoadCommand"]:
    if len(data) != struct.calcsize(cls._FMT):
      return None
    f = struct.unpack(cls._FMT, data)
    if f[0] != cls.MAGIC:
      return None
    return cls(f[1], f[2], f[3], f[4])


def sim_endpoint(host: str = "127.0.0.1") -> UdpEndpoint:
  return UdpEndpoint(CMD_PORT, STATE_PORT, host)


def bridge_endpoint(host: str = "127.0.0.1") -> UdpEndpoint:
  return UdpEndpoint(STATE_PORT, CMD_PORT, host)


def camera_shm(width: int = 0, height: int = 0, create: bool = False) -> CameraShm:
  return CameraShm(width, height, create=create, name=CAMERA_SHM_NAME)

