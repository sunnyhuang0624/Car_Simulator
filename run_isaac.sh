#!/bin/bash
# Start the road simulator in Isaac Sim. Extra args go to isaac/road_sim.py:
#   ./run_isaac.sh                      # GUI + device camera
#   ./run_isaac.sh --headless
#   ./run_isaac.sh --scenario lead --track stadium
set -e
ISAAC_SIM_PATH="${ISAAC_SIM_PATH:-/isaac-sim}"
DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"

if [[ ! -x "$ISAAC_SIM_PATH/python.sh" ]]; then
  echo "Isaac Sim not found at $ISAAC_SIM_PATH (set ISAAC_SIM_PATH)" >&2
  exit 1
fi

# Isaac ships its own Python 3.11; don't let ROS / openpilot venv paths leak in.
unset PYTHONPATH PYTHONHOME VIRTUAL_ENV

cd "$DIR"
exec "$ISAAC_SIM_PATH/python.sh" "$DIR/isaac/road_sim.py" "$@"
