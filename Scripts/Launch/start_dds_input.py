"""Attach DDS movement input after the working scene startup; do not reset it."""

import importlib
import sys
from pathlib import Path


scripts_path = Path("/workspace/Isaac_test/Scripts")
if not scripts_path.is_dir():
    scripts_path = Path(__file__).resolve().parents[1]
scripts_path = str(scripts_path)
if scripts_path not in sys.path:
    sys.path.insert(0, scripts_path)

old_receiver = sys.modules.get("DDS.g1_command_receiver")
if old_receiver is not None:
    old_receiver.stop()

receiver = importlib.import_module("DDS.g1_command_receiver")
path = Path(receiver.__file__)
exec(compile(path.read_text(encoding="utf-8"), str(path), "exec"), vars(receiver))
receiver.start()
