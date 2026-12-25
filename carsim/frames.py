"""IMU frame helper (stdlib only).

The comma 3/3X IMU (LSM6DS3) reports in its own chip frame; locationd maps it to the
device FRD frame with   device = (-v[2], -v[1], -v[0])   (locationd.cc), so the inverse
mapping is  v = (-d[2], -d[1], -d[0]).
"""
from typing import Sequence, Tuple


def frd_to_imu_raw(v: Sequence[float]) -> Tuple[float, float, float]:
  return (-v[2], -v[1], -v[0])
