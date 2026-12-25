#!/usr/bin/env python3
"""Bridge between the Isaac road sim (isaac/road_sim.py) and openpilot.

openpilot drives a simulated Honda Civic 2016, the same car as openpilot's tools/sim (CARLA):
  * car CAN (speed, steering angle, cruise buttons) via tools/sim/lib/can.py
  * accelerometer / gyroscope / GPS from the vehicle model
  * wide road camera over VisionIPC from the rendered windshield camera
  * openpilot's carControl.actuators (accel, steeringAngleDeg) are sent to the vehicle model

Keyboard (type + Enter): 1 = cruise up, 2 = cruise down, 3 = cancel, r = reset, q = quit.
"""
import argparse
import math
import os
import select
import sys
import threading
import time
from typing import Optional

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__))))  # repo root
from carsim.paths import add_openpilot_to_path  # noqa: E402

add_openpilot_to_path()

import cereal.messaging as messaging
from cereal import log
from common.params import Params
from selfdrive.car.honda.values import CruiseButtons
from selfdrive.test.helpers import set_params_enabled
from carsim.openpilot_io import Camerad, Nv12Converter, fake_driver_monitoring_thread
from carsim.frames import frd_to_imu_raw
from carsim.protocol import FLAG_ENGAGED, FLAG_RESET, RoadCommand, RoadState, bridge_endpoint, camera_shm
from tools.sim.lib.can import can_function

STATE_TIMEOUT = 0.5
STEER_RATE_DEG = 0.5   # steering wheel deg per 10 ms tick, as in tools/sim/bridge.py
BUTTON_FRAMES = 5      # hold / release a cruise button for this many CAN frames
ORIGIN_LAT, ORIGIN_LON = 37.7749, -122.4194


def camera_thread(exit_event: threading.Event):
  camerad = Camerad()
  shm, conv, last_id = None, None, -1
  while not exit_event.is_set():
    if shm is None:
      try:
        shm = camera_shm()
        conv = Nv12Converter(shm.width, shm.height)
        print(f"bridge: camera connected ({shm.width}x{shm.height})")
      except FileNotFoundError:
        time.sleep(0.5)
        continue
    frame = shm.read(last_id)
    if frame is None:
      time.sleep(0.003)
      continue
    last_id = frame[0]
    camerad.send(conv.convert(frame[2]))


def panda_thread(exit_event: threading.Event):
  pm = messaging.PubMaster(["pandaStates", "peripheralState"])
  params = Params()
  while not exit_event.is_set():
    # boardd's handshake: car fingerprinting waits for this (selfdrive/car/fw_versions.py)
    if params.get_bool("FirmwareObdQueryDone") and not params.get_bool("ObdMultiplexingDisabled"):
      params.put_bool("ObdMultiplexingDisabled", True)
    dat = messaging.new_message("pandaStates", 1)
    dat.valid = True
    dat.pandaStates[0] = {"ignitionLine": True, "pandaType": "blackPanda", "controlsAllowed": True,
                          "safetyModel": "hondaNidec"}
    pm.send("pandaStates", dat)
    dat = messaging.new_message("peripheralState")
    dat.valid = True
    dat.peripheralState = {"pandaType": log.PandaState.PandaType.blackPanda, "voltage": 12000,
                           "current": 5678, "fanSpeedRpm": 1000}
    pm.send("peripheralState", dat)
    time.sleep(0.5)


class RoadBridge:
  def __init__(self, args):
    self.args = args
    self.pm = messaging.PubMaster(["can", "accelerometer", "gyroscope", "gpsLocationExternal"])
    self.sm = messaging.SubMaster(["carControl", "controlsState"])
    self.ep = bridge_endpoint()
    self.exit_event = threading.Event()
    self.state: Optional[RoadState] = None
    self.state_t = 0.
    self.can_idx = 0
    self.steer_out = 0.
    self.reset_requested = False
    self.manual_buttons = []        # queued cruise buttons from the keyboard
    self.button = 0
    self.button_frames = 0
    self.cmd_seq = 0
    self.engaged_once = False

  # --- cruise buttons --------------------------------------------------------------
  def next_button(self) -> int:
    """Press/release sequencing: each button is held BUTTON_FRAMES then released BUTTON_FRAMES."""
    if self.button_frames > 0:
      self.button_frames -= 1
      return self.button if self.button_frames >= BUTTON_FRAMES else 0
    want = 0
    if self.manual_buttons:
      want = self.manual_buttons.pop(0)
    elif self.args.auto_engage and self.state is not None and self.state.sim_time > self.args.engage_after:
      cs = self.sm["controlsState"]
      if self.sm.rcv_frame["controlsState"] > 0:
        if not cs.enabled:
          # SET engages; RES alone is blocked while no cruise speed is set (resumeBlocked)
          if cs.engageable or not self.engaged_once:
            want = CruiseButtons.DECEL_SET
        elif cs.vCruise < self.args.cruise_kph - 1.:
          want = CruiseButtons.RES_ACCEL
    if want:
      self.button, self.button_frames = want, 2 * BUTTON_FRAMES
      return want
    return 0

  # --- openpilot -> vehicle -----------------------------------------------------
  def send_command(self):
    cc = self.sm["carControl"]
    engaged = bool(self.sm["controlsState"].enabled) and self.sm.rcv_frame["carControl"] > 0
    self.engaged_once |= engaged
    speed = self.state.speed if self.state else 0.
    if engaged:
      accel = cc.actuators.accel
      target = cc.actuators.steeringAngleDeg
    else:
      accel = -2.0 if speed > 0.1 else 0.   # driver holds the brake when not engaged
      target = self.steer_out
    self.steer_out += max(-STEER_RATE_DEG, min(STEER_RATE_DEG, target - self.steer_out))
    flags = (FLAG_ENGAGED if engaged else 0) | (FLAG_RESET if self.reset_requested else 0)
    self.reset_requested = False
    self.ep.send(RoadCommand(self.cmd_seq, float(accel), float(self.steer_out), flags).pack())
    self.cmd_seq += 1

  # --- vehicle -> openpilot -----------------------------------------------------
  def publish(self, s: RoadState):
    engaged = bool(self.sm["controlsState"].enabled)
    can_function(self.pm, s.speed, s.steer_deg, self.can_idx, self.next_button(), engaged)
    self.can_idx += 1

    # IMU in the device frame (FRD); the sim reports z-up / left-positive values.
    accel_frd = (s.a_long, -s.a_lat, -9.81)
    gyro_frd = (0., 0., -s.yaw_rate)
    ts = int(time.monotonic() * 1e9)
    dat = messaging.new_message("accelerometer")
    dat.accelerometer.sensor, dat.accelerometer.type = 1, 1  # SENSOR_ACCELEROMETER
    dat.accelerometer.source = log.SensorEventData.SensorSource.lsm6ds3
    dat.accelerometer.timestamp = ts
    dat.accelerometer.init("acceleration")
    dat.accelerometer.acceleration.v = list(frd_to_imu_raw(accel_frd))
    self.pm.send("accelerometer", dat)
    dat = messaging.new_message("gyroscope")
    dat.gyroscope.sensor, dat.gyroscope.type = 5, 16  # SENSOR_GYRO_UNCALIBRATED
    dat.gyroscope.source = log.SensorEventData.SensorSource.lsm6ds3
    dat.gyroscope.timestamp = ts
    dat.gyroscope.init("gyroUncalibrated")
    dat.gyroscope.gyroUncalibrated.v = list(frd_to_imu_raw(gyro_frd))
    self.pm.send("gyroscope", dat)

    if s.seq % 10 == 0:
      self.publish_gps(s)

  def publish_gps(self, s: RoadState):
    lat = ORIGIN_LAT + s.y / 111320.            # sim +y = north, +x = east
    lon = ORIGIN_LON + s.x / (111320. * math.cos(math.radians(ORIGIN_LAT)))
    v_n, v_e = s.speed * math.sin(s.yaw), s.speed * math.cos(s.yaw)
    dat = messaging.new_message("gpsLocationExternal")
    dat.gpsLocationExternal = {
      "unixTimestampMillis": int(time.time() * 1000), "flags": 1, "accuracy": 1.0, "verticalAccuracy": 1.0,
      "speedAccuracy": 0.1, "bearingAccuracyDeg": 0.1, "vNED": [v_n, v_e, 0.],
      "bearingDeg": math.degrees(math.atan2(v_e, v_n)) % 360., "latitude": lat, "longitude": lon,
      "altitude": 10., "speed": s.speed, "source": log.GpsLocationData.SensorSource.ublox,
    }
    self.pm.send("gpsLocationExternal", dat)

  # --- main loop ------------------------------------------------------------------
  def keyboard_thread(self):
    print("bridge: 1 = cruise up, 2 = cruise down, 3 = cancel, r = reset, q = quit (then Enter)")
    keys = {"1": CruiseButtons.RES_ACCEL, "2": CruiseButtons.DECEL_SET, "3": CruiseButtons.CANCEL}
    while not self.exit_event.is_set():
      r, _, _ = select.select([sys.stdin], [], [], 0.2)
      if r:
        k = sys.stdin.readline().strip().lower()
        if k in keys:
          self.manual_buttons.append(keys[k])
        elif k == "r":
          self.reset_requested = True
        elif k == "q":
          self.exit_event.set()

  def run(self):
    threads = [threading.Thread(target=f, args=(self.exit_event,), daemon=True)
               for f in (camera_thread, panda_thread, fake_driver_monitoring_thread)]
    if sys.stdin.isatty():
      threads.append(threading.Thread(target=self.keyboard_thread, daemon=True))
    for t in threads:
      t.start()

    print("bridge: waiting for road sim ...")
    connected, last_print = False, 0.
    try:
      while not self.exit_event.is_set():
        r, _, _ = select.select([self.ep.sock], [], [], 0.02)
        now = time.monotonic()
        self.sm.update(0)
        if r:
          for raw in self.ep.recv_all():
            st = RoadState.unpack(raw)
            if st is None:
              continue
            self.state, self.state_t = st, now
            if not connected:
              print("bridge: road sim connected")
              connected = True
            self.publish(st)
            self.send_command()
        elif connected and now - self.state_t > STATE_TIMEOUT:
          print("bridge: road sim lost")
          connected = False

        if self.state is not None and now - last_print > 1.:
          last_print = now
          cs, s = self.sm["controlsState"], self.state
          print(f"v={s.speed:5.2f} lane_off={s.lane_offset:+5.2f} engaged={cs.enabled} "
                f"vCruise={cs.vCruise:5.1f} accel={self.sm['carControl'].actuators.accel:+5.2f} "
                f"steer={self.steer_out:+6.1f} alert='{cs.alertText1}'")
    except KeyboardInterrupt:
      pass
    finally:
      self.exit_event.set()
      self.ep.close()


def setup_params():
  set_params_enabled()
  params = Params()
  msg = messaging.new_message("liveCalibration")
  msg.liveCalibration.validBlocks = 20
  msg.liveCalibration.rpyCalib = [0.0, 0.0, 0.0]
  params.put("CalibrationParams", msg.to_bytes())
  params.put_bool("WideCameraOnly", True)
  params.put_bool("UbloxAvailable", True)
  params.put_bool("JoystickDebugMode", False)  # comma_body_sim turns this on


def main():
  parser = argparse.ArgumentParser(description="Isaac road sim <-> openpilot bridge")
  parser.add_argument("--no_auto_engage", dest="auto_engage", action="store_false",
                      help="engage manually with 1/2/3 instead")
  parser.add_argument("--engage_after", type=float, default=5., help="sim seconds before auto-engage starts")
  parser.add_argument("--cruise_kph", type=float, default=90.)
  args = parser.parse_args()
  setup_params()
  RoadBridge(args).run()


if __name__ == "__main__":
  main()
