# Script Editor: undo start_all in reverse order (neck, ROS 2 graph, sensor readers, robot), then report leftovers.

import asyncio
import sys

import carb
import omni.kit.app
import omni.usd

SDG_PIPELINE = "/Render/PostProcess/SDGPipeline"
ROS_GRAPH = "/G1SensorROS2"


def _stop(label, module_name, call):
    # Use the already-loaded module: a fresh import would hold no running state to stop.
    module = sys.modules.get(module_name)
    if module is None:
        carb.log_warn(f"STOP ALL: {label} was not loaded; nothing to stop")
        return True
    try:
        call(module)
        carb.log_warn(f"STOP ALL: {label} stopped")
        return True
    except Exception as error:
        carb.log_error(f"STOP ALL: {label} failed to stop: {error!r}")
        return False


def _leftovers():
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        return []
    found = [ROS_GRAPH] if stage.GetPrimAtPath(ROS_GRAPH) else []
    pipeline = stage.GetPrimAtPath(SDG_PIPELINE)
    if pipeline:
        found += [str(child.GetPath()) for child in pipeline.GetChildren() if child.GetName().startswith("G1_")]
    return found


async def stop_all():
    results = [
        _stop("neck", "Neck.neck", lambda m: m.stop()),
        _stop("ROS 2 graph", "Sensors.g1_ros2", lambda m: m.stop()),
        _stop("sensor readers", "Sensors.g1_sensors", lambda m: m.stop()),
        _stop("robot and timeline", "main", lambda m: m.stop_main()),
    ]
    # Graph and writer removal finishes on later app updates.
    for _ in range(5):
        await omni.kit.app.get_app().next_update_async()
    leftovers = _leftovers()
    if leftovers:
        carb.log_warn("STOP ALL: still on the stage (restart Isaac Sim for a fully clean start):\n  " + "\n  ".join(leftovers))
    if all(results) and not leftovers:
        carb.log_warn("STOP ALL: done. Nothing of start_all is left running.")
    else:
        carb.log_warn("STOP ALL: finished with problems; see above.")


stop_all_task = asyncio.ensure_future(stop_all())
