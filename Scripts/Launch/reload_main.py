"""Reload and start in the Script Editor; optional arm_pose selects a baseline."""

import importlib
import sys
from pathlib import Path


scripts_path = "/workspace/Isaac_test/Scripts"
if scripts_path not in sys.path:
    sys.path.insert(0, scripts_path)

old_main = sys.modules.get("main")
if old_main is not None:
    old_main.stop_main()

# Execute saved source directly, since ordinary reload kept stale classes in
# this Isaac Sim session. Reload dependencies before the modules importing them.
for module_name in (
    "Control.joint_settings",
    "Control.g1_control",
    "Control.g1_policy",
    "Control.g1_balance",
    "Control.g1_hang",
    "main",
):
    module = importlib.import_module(module_name)
    path = Path(module.__file__)
    source = path.read_text(encoding="utf-8")
    exec(compile(source, str(path), "exec"), vars(module))

g1_main = importlib.import_module("main")
# Default to the user's recording. Passing {"arm_pose": "reference"} as this
# script's exec globals selects the comparison pose before the first callback.
g1_main.start_main(arm_pose=globals().get("arm_pose", "recorded"))
