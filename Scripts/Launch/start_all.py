"""Script Editor: start the robot, then the ROS 2 sensors, then the neck on ROS 2."""

import asyncio
import importlib
import sys
import traceback
from pathlib import Path

import carb


scripts = Path("/workspace/Isaac_test/Scripts")
if not scripts.is_dir():
    scripts = Path(__file__).resolve().parents[1]
if str(scripts) not in sys.path:
    sys.path.insert(0, str(scripts))


def _run(name):
    path = scripts / "Launch" / name
    scope = {"__file__": str(path), "__name__": "start_all_" + name}
    exec(compile(path.read_text(encoding="utf-8"), str(path), "exec"), scope)
    return scope


async def start_all():
    step = "robot"
    try:
        await _run("start_robot.py")["robot_startup_task"]
        # start_robot.py logs its own errors; a running balance means it worked
        balance = getattr(sys.modules.get("main"), "balance", None)
        if balance is None or not balance.running:
            raise RuntimeError("robot did not start; see G1 STARTUP FAILED above")

        step = "sensors"
        _run("start_sensor_ros2.py")

        step = "neck"
        neck = importlib.import_module("Neck.neck")
        neck.start(source="ros2_target")

        carb.log_warn("START ALL: ready. Robot balancing, sensors on ROS 2, neck on /g1/neck/target.")
    except Exception:
        carb.log_error(f"START ALL FAILED at {step}:\n" + traceback.format_exc())


start_all_task = asyncio.ensure_future(start_all())
