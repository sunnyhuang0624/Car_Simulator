#!/bin/bash
# Run openpilot on a simulated Honda Civic 2016 for the Isaac road sim (pair with bridge.py).
# The bridge provides panda, sensors and camera, so the hardware daemons are blocked.

export PASSIVE="0"
export NOBOARD="1"
export SIMULATION="1"
export SKIP_FW_QUERY="1"
export FINGERPRINT="HONDA CIVIC 2016"

export BLOCK="camerad,loggerd,encoderd,micd,boardd,pandad,sensord"
if [[ -n "$CI" || -n "$NO_UI" ]]; then
  export BLOCK="${BLOCK},ui"
fi

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null && pwd )"
# openpilot checkout (this repo lives outside it)
OP_ROOT="${OPENPILOT_ROOT:-$HOME/openpilot}"
if [[ ! -d "$OP_ROOT/selfdrive" ]]; then
  echo "openpilot not found at $OP_ROOT (set OPENPILOT_ROOT)" >&2
  exit 1
fi
# manager.py runs via `/usr/bin/env python3`; make that the repo's venv if one isn't active.
if [[ -z "$VIRTUAL_ENV" && -x "$OP_ROOT/.venv/bin/python3" ]]; then
  export PATH="$OP_ROOT/.venv/bin:$PATH"
fi
export PYTHONPATH="$OP_ROOT"
cd "$OP_ROOT/selfdrive/manager" && exec ./manager.py
