"""Hang the balancing G1 still, like a gantry. Run Launch/release_robot.py to let go."""

import importlib
import sys
from pathlib import Path

import carb


scripts = Path("/workspace/Isaac_test/Scripts")
if not scripts.is_dir():
    scripts = Path(__file__).resolve().parents[1]
if str(scripts) not in sys.path:
    sys.path.insert(0, str(scripts))

main = sys.modules.get("main")
if main is None or getattr(main, "balance", None) is None:
    raise RuntimeError("Run Launch/start_robot.py first.")
hang = importlib.import_module("Control.g1_hang")

# Same frame: balance off, hang on, so the robot is never left uncontrolled.
main.balance.stop()
hang.start(main.controller)
carb.log_warn(
    "G1 HANG: robot hanging; the torso settles in ~2 s. "
    "Run Launch/release_robot.py to balance again."
)
