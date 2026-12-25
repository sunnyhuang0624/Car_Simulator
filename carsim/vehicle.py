"""Ego vehicle model for control testing (stdlib only).

Kinematic bicycle with actuator dynamics, matching what openpilot commands through
carControl.actuators (the same signals tools/sim/bridge.py feeds to CARLA):
  * accel (m/s^2): first-order lag, limited by max accel / max brake, minus drag
  * steeringAngleDeg (steering wheel): rate limit + first-order lag, / steer ratio
The understeer gradient makes the response speed-dependent like a real car.
Defaults are the openpilot Honda Civic 2016 values (selfdrive/car/honda).
"""
import math
from dataclasses import dataclass

G = 9.81


@dataclass
class VehicleParams:
  wheelbase: float = 2.70            # CivicParams.WHEELBASE
  steer_ratio: float = 15.38
  center_to_front: float = 2.70 * 0.4
  max_steer_wheel_deg: float = 470.
  steer_rate_deg_s: float = 360.     # steering wheel
  steer_tau: float = 0.08            # s, EPS response
  accel_tau: float = 0.35            # s, powertrain/brake response
  max_accel: float = 2.5
  max_brake: float = 7.0
  drag_coeff: float = 0.0004         # a_drag = c * v^2 + rolling
  rolling: float = 0.08
  understeer_grad: float = 0.0012    # rad / (m/s^2)
  length: float = 4.6
  width: float = 1.8


class Vehicle:
  def __init__(self, p: VehicleParams = VehicleParams()):
    self.p = p
    self.reset(0., 0., 0., 0.)

  def reset(self, x: float, y: float, yaw: float, v: float = 0.):
    self.x, self.y, self.yaw, self.v = x, y, yaw, v
    self.a = 0.               # actual longitudinal accel (from actuators, before drag)
    self.a_long = 0.          # net longitudinal accel
    self.steer_deg = 0.       # actual steering wheel angle
    self.yaw_rate = 0.
    self.a_lat = 0.

  def step(self, accel_cmd: float, steer_cmd_deg: float, dt: float) -> None:
    p = self.p
    # longitudinal
    accel_cmd = max(-p.max_brake, min(p.max_accel, accel_cmd))
    self.a += (accel_cmd - self.a) * (1. - math.exp(-dt / p.accel_tau))
    drag = p.drag_coeff * self.v ** 2 + (p.rolling if self.v > 0.01 else 0.)
    a_net = self.a - drag
    if self.v <= 0. and a_net < 0.:
      a_net = 0.  # no reversing
    self.v = max(0., self.v + a_net * dt)
    self.a_long = a_net

    # steering: rate limit, then lag
    target = max(-p.max_steer_wheel_deg, min(p.max_steer_wheel_deg, steer_cmd_deg))
    max_step = p.steer_rate_deg_s * dt
    target = self.steer_deg + max(-max_step, min(max_step, target - self.steer_deg))
    self.steer_deg += (target - self.steer_deg) * (1. - math.exp(-dt / p.steer_tau))

    # bicycle with understeer: delta = L*k + K*a_lat = (L + K*v^2)*k
    delta = math.radians(self.steer_deg) / p.steer_ratio
    curvature = delta / (p.wheelbase + p.understeer_grad * self.v ** 2)
    self.yaw_rate = self.v * curvature
    self.a_lat = self.v * self.yaw_rate
    self.yaw += self.yaw_rate * dt
    self.x += self.v * math.cos(self.yaw) * dt
    self.y += self.v * math.sin(self.yaw) * dt
