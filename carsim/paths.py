"""Locate openpilot. These sims live outside the openpilot tree.

Set OPENPILOT_ROOT if openpilot is not at ~/openpilot. Only the openpilot-side scripts
(bridge, tuning, joystick, tests) need it; the Isaac Sim scripts are stdlib + Isaac only.
"""
import os
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def openpilot_root() -> str:
  return os.path.abspath(os.path.expanduser(os.environ.get("OPENPILOT_ROOT", "~/openpilot")))


def add_openpilot_to_path() -> str:
  op = openpilot_root()
  if not os.path.isdir(os.path.join(op, "selfdrive")):
    raise SystemExit(f"openpilot not found at {op}: set OPENPILOT_ROOT to your openpilot checkout")
  if op not in sys.path:
    sys.path.append(op)
  return op
