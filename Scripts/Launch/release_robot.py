"""Let go of the hanging G1 and balance again. DDS input stays attached throughout."""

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
if not hang.is_hanging():
    raise RuntimeError("Robot is not hanging; run Launch/hang_robot.py first.")

# Same frame: hang off, balance on.
hang.stop()
main.balance.set_command()
main.balance.start(arm_pose="recorded")
carb.log_warn("G1 RELEASE: balance running")
