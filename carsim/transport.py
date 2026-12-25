"""Transport between the Isaac process and the bridge (stdlib only).

  * UDP: state (sim -> bridge) and commands (bridge -> sim), newest datagram wins
  * POSIX shared memory: latest RGB camera frame, guarded by a seqlock counter
"""
import socket
import struct
from dataclasses import dataclass, field
from multiprocessing import shared_memory
from typing import Optional, Tuple

CAMERA_SHM_NAME = "car_sim_cam"


class UdpEndpoint:
  """Non-blocking UDP socket that keeps only the newest datagram when drained."""

  def __init__(self, bind_port: int, send_port: int, host: str = "127.0.0.1"):
    self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    self.sock.bind((host, bind_port))
    self.sock.setblocking(False)
    self.dest = (host, send_port)

  def send(self, payload: bytes) -> None:
    try:
      self.sock.sendto(payload, self.dest)
    except OSError:
      pass  # peer not up yet

  def recv_all(self):
    out = []
    while True:
      try:
        out.append(self.sock.recv(4096))
      except (BlockingIOError, InterruptedError):
        return out
      except ConnectionRefusedError:
        continue

  def close(self) -> None:
    self.sock.close()


# ---- camera shared memory ----------------------------------------------------
# header: seq (u64, odd while writing), width, height, frame_id (u32), sim_time (f64)
_CAM_HDR = struct.Struct("<QIIId")


@dataclass
class CameraShm:
  width: int
  height: int
  create: bool = False
  name: str = CAMERA_SHM_NAME
  _shm: shared_memory.SharedMemory = field(init=False, repr=False)
  _seq: int = field(init=False, default=0)

  def __post_init__(self):
    size = _CAM_HDR.size + self.width * self.height * 3
    if self.create:
      try:
        old = shared_memory.SharedMemory(name=self.name)
        old.close()
        old.unlink()
      except FileNotFoundError:
        pass
      self._shm = shared_memory.SharedMemory(name=self.name, create=True, size=size)
      _CAM_HDR.pack_into(self._shm.buf, 0, 0, self.width, self.height, 0, 0.)
    else:
      self._shm = shared_memory.SharedMemory(name=self.name)
      # Python's resource tracker would unlink the segment when this reader exits.
      try:
        from multiprocessing import resource_tracker
        resource_tracker.unregister(self._shm._name, "shared_memory")  # type: ignore[attr-defined]
      except Exception:
        pass
      _, self.width, self.height, _, _ = _CAM_HDR.unpack_from(self._shm.buf, 0)

  def write(self, rgb: bytes, frame_id: int, sim_time: float) -> None:
    n = self.width * self.height * 3
    self._seq += 1  # odd: writing
    _CAM_HDR.pack_into(self._shm.buf, 0, self._seq, self.width, self.height, frame_id, sim_time)
    self._shm.buf[_CAM_HDR.size:_CAM_HDR.size + n] = rgb[:n]
    self._seq += 1  # even: done
    _CAM_HDR.pack_into(self._shm.buf, 0, self._seq, self.width, self.height, frame_id, sim_time)

  def read(self, last_frame_id: int = -1) -> Optional[Tuple[int, float, bytes]]:
    """Return (frame_id, sim_time, rgb bytes) if a new, consistent frame is available."""
    seq0, w, h, frame_id, t = _CAM_HDR.unpack_from(self._shm.buf, 0)
    if seq0 == 0 or seq0 & 1 or frame_id == last_frame_id:
      return None
    data = bytes(self._shm.buf[_CAM_HDR.size:_CAM_HDR.size + w * h * 3])
    seq1 = _CAM_HDR.unpack_from(self._shm.buf, 0)[0]
    if seq1 != seq0:
      return None
    return frame_id, t, data

  def close(self) -> None:
    self._shm.close()
    if self.create:
      try:
        self._shm.unlink()
      except FileNotFoundError:
        pass
