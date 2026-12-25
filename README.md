# car_sim: Isaac Sim road and traffic simulator for openpilot

A road simulator for testing **unmodified openpilot**'s car control (lane keeping, cruise and
following) on a 3-lane loop road with scripted traffic, rendered in Isaac Sim 5.1. openpilot
sees a simulated Honda Civic 2016 (the same car as openpilot's CARLA bridge) and drives it from
the rendered windshield camera.

![Isaac Sim road scene with traffic](docs/images/road_chase.jpg)

## How it works

```
 isaac/road_sim.py                       bridge.py                        openpilot
 (Isaac Sim, Python 3.11)                (openpilot venv)                 (FINGERPRINT="HONDA CIVIC 2016")
 road + traffic + vehicle  -- UDP state --> car CAN, IMU, GPS        -->  controlsd, plannerd
 windshield camera         -- shm ------->  VisionIPC road camera    -->  modeld
 kinematic bicycle model   <- UDP cmd ----  accel + steering angle   <--  carControl.actuators
```

* **World** (`carsim/world.py`): road geometry (`road.py`), a kinematic bicycle model with
  steering-rate limits and understeer (`vehicle.py`, Civic: wheelbase 2.70 m, steer ratio 15.38),
  and scripted traffic (`scenarios.py`). Stepped at 100 Hz in real time; the camera renders at 20 Hz.
* **Bridge**: plays panda, sensord and camerad. It presses SET after 5 s to engage and raises the
  cruise speed to 90 km/h, so a run needs no keyboard.
* **Log**: a CSV every 0.1 s with speed, accel command, steering, lane offset, heading error, road
  curvature, lead gap and speed, engaged flag and collisions.

## Scenarios and tracks

| `--scenario` | What it tests |
| --- | --- |
| `empty` | Lane keeping on curves at the set speed |
| `lead` | Lead car pulls away, cruises at 20 m/s, brakes to 6 m/s at t = 70 s, resumes |
| `traffic` | `lead` plus side traffic and a cut-in from the left lane at t = 118 s |

Tracks (`--track`): `scenic` (default, curves both ways) and `stadium` (two straights, two arcs).

## Requirements

* openpilot checkout with a working venv (tested on commit `d891d3df4`, about v0.9.1). Set
  `OPENPILOT_ROOT` if it is not at `~/openpilot`.
* Isaac Sim 5.1 (`ISAAC_SIM_PATH`, default `/isaac-sim`) and an RTX GPU.
* If ROS is sourced in your shell, run the Python commands with `env -u PYTHONPATH`.

## Run

Three terminals. `PY` is openpilot's venv Python, e.g. `PY=~/openpilot/.venv/bin/python`.

```bash
./run_isaac.sh --scenario traffic --log logs/run.csv     # 1. Isaac Sim road scene
$PY bridge.py                                            # 2. bridge (auto-engage at 5 s)
./launch_openpilot.sh                                    # 3. openpilot
```

Bridge keyboard (type + Enter): `1` cruise up, `2` cruise down, `3` cancel, `r` reset, `q` quit.

## Results

`results/run_traffic.csv`, traffic scenario, RTX 4060 Laptop:

| Metric | Value |
| --- | --- |
| Engaged driving | 52.6 s |
| Mean / max lane offset (after the first 20 s) | 0.16 m / 0.61 m |
| Minimum gap to the lead car | 16.8 m |
| Top speed | 15.9 m/s (still accelerating toward 90 km/h) |
| Collisions | 0 |

openpilot then disengaged with "Communication Issue Between Processes" (`liveTorqueParameters`
invalid and one CAN receive timeout) at a load average of about 10: Isaac rendering and CPU-only
modeld share one laptop. Running modeld on the GPU, lowering `--render_scale`, or running Isaac
on a second machine should remove this. The cut-in at t = 118 s was not reached in that run.

### Long runs: lateral oscillation above about 22 m/s

Two later runs did not disengage, which shows the next limit:

![Lane offset, speed and lead gap of three runs](docs/images/road_compare.png)

* Until about t = 78 s (straights and R = 500 m curves, up to about 22 m/s) the car keeps
  |lane offset| under 1 m, with a steady 0.3 to 0.5 m bias to the outside of curves.
* Above about 22 m/s, and in R = 250 m curves, a steering oscillation starts and grows until the
  car leaves its lane (then collisions with side traffic are logged).
* A glossy ego hood that mirrored the sky into the camera was ruled out: a matte hood (current
  default) fails the same way. paramsd learned only small changes (steer ratio 15.8 vs 15.38,
  stiffness 0.91, angle offset 0.18 deg).
* The breakdown depends on speed, which points to too much delay in the steering loop (bridge rate limit
  of 0.5 deg per 10 ms, vehicle steering lag, 20 Hz camera) and to a mismatch between this vehicle
  model's understeer and openpilot's Civic model. Next: use openpilot's own `VehicleModel` and
  Civic parameters in `carsim/vehicle.py`, remove the extra rate limit, and repeat with
  `analyze_log.py`.

```bash
$PY analyze_log.py results/run_traffic.csv logs/run_matte.csv --plot compare.png
```

## Tests

```bash
env -u PYTHONPATH $PY -m pytest tests
```

8 tests: road geometry and loop closure, the vehicle model, the wire protocol, and a reference
pure-pursuit + gap controller that drives 200 s of the traffic scenario with no collision and
lane offset under 0.5 m (checks that the scenarios are drivable).

## Layout

```
carsim/        road, vehicle, scenarios, world, protocol, transport (stdlib only)
               openpilot_io.py: fake camerad + driver monitoring (bridge side)
isaac/         road_sim.py (Isaac loop), road_scene.py (road meshes, lane lines, trees, cars)
bridge.py      openpilot side
analyze_log.py summarize / compare run logs (lane offset, gaps, collisions, plots)
results/       sample run log
run_isaac.sh, launch_openpilot.sh
tests/
```
# Car_Simulator
