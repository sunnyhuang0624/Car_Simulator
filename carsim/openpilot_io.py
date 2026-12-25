"""openpilot-side helpers for the bridge: a fake camerad (VisionIPC) and fake driver monitoring."""
import threading
import time

import numpy as np

import cereal.messaging as messaging
from cereal.visionipc import VisionIpcServer, VisionStreamType
from common.realtime import DT_DMON

from carsim.camera import DEFAULT_CAMERA

W, H = DEFAULT_CAMERA.out_width, DEFAULT_CAMERA.out_height


class Nv12Converter:
  """RGB (any size) -> NV12 at W x H using nearest-neighbour upscaling and BT.601 integer math."""

  def __init__(self, src_w: int, src_h: int):
    self.src_w, self.src_h = src_w, src_h
    self.y_rows = (np.arange(H) * src_h // H)[:, None]
    self.y_cols = (np.arange(W) * src_w // W)[None, :]
    self.uv_rows = (np.arange(0, H, 2) * src_h // H)[:, None]
    self.uv_cols = (np.arange(0, W, 2) * src_w // W)[None, :]

  def convert(self, rgb_bytes: bytes) -> bytes:
    rgb = np.frombuffer(rgb_bytes, dtype=np.uint8).reshape(self.src_h, self.src_w, 3).astype(np.int32)
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    y_small = ((66 * r + 129 * g + 25 * b + 128) >> 8) + 16
    y = y_small[self.y_rows, self.y_cols].astype(np.uint8)
    rs, gs, bs = r[self.uv_rows, self.uv_cols], g[self.uv_rows, self.uv_cols], b[self.uv_rows, self.uv_cols]
    u = ((-38 * rs - 74 * gs + 112 * bs + 128) >> 8) + 128
    v = ((112 * rs - 94 * gs - 18 * bs + 128) >> 8) + 128
    uv = np.empty((H // 2, W), dtype=np.uint8)
    uv[:, 0::2] = np.clip(u, 0, 255)
    uv[:, 1::2] = np.clip(v, 0, 255)
    return y.tobytes() + uv.tobytes()


class Camerad:
  def __init__(self):
    self.pm = messaging.PubMaster(["wideRoadCameraState"])
    self.server = VisionIpcServer("camerad")
    self.server.create_buffers(VisionStreamType.VISION_STREAM_WIDE_ROAD, 5, False, W, H)
    self.server.start_listener()
    self.frame_id = 0
    self.blank = (np.full(W * H, 16, np.uint8).tobytes() + np.full(W * H // 2, 128, np.uint8).tobytes())

  def send(self, nv12: bytes) -> None:
    eof = int(self.frame_id * 0.05 * 1e9)
    self.server.send(VisionStreamType.VISION_STREAM_WIDE_ROAD, nv12, self.frame_id, eof, eof)
    dat = messaging.new_message("wideRoadCameraState")
    dat.wideRoadCameraState = {"frameId": self.frame_id, "transform": [1., 0., 0., 0., 1., 0., 0., 0., 1.]}
    self.pm.send("wideRoadCameraState", dat)
    self.frame_id += 1


def fake_driver_monitoring_thread(exit_event: threading.Event):
  pm = messaging.PubMaster(["driverStateV2", "driverMonitoringState"])
  while not exit_event.is_set():
    dat = messaging.new_message("driverStateV2")
    dat.driverStateV2.leftDriverData.faceOrientation = [0., 0., 0.]
    dat.driverStateV2.leftDriverData.faceProb = 1.0
    dat.driverStateV2.rightDriverData.faceOrientation = [0., 0., 0.]
    dat.driverStateV2.rightDriverData.faceProb = 1.0
    pm.send("driverStateV2", dat)

    dat = messaging.new_message("driverMonitoringState")
    dat.driverMonitoringState = {"faceDetected": True, "isDistracted": False, "awarenessStatus": 1.}
    pm.send("driverMonitoringState", dat)
    time.sleep(DT_DMON)
