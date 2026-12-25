import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from carsim.paths import add_openpilot_to_path  # noqa: E402

add_openpilot_to_path()
