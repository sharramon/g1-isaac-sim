from __future__ import annotations

ROBOT_PATH = "/World/G1_Robot"
_runtime = None


def neck_config(robot_path: str = ROBOT_PATH) -> dict:
    yaw_path = f"{robot_path}/torso_link/neck_yaw"
    return {
        "max_speed_deg_s": 300,
        "center_speed_deg_s": 30,
        "axes": {
            "yaw": {"path": yaw_path, "op": "xformOp:rotateZ", "min": -1.4, "max": 1.4, "direction": 1},
            "pitch": {"path": f"{yaw_path}/neck_pitch", "op": "xformOp:rotateY", "min": -0.6, "max": 0.8,
                      "direction": -1},
        },
    }

def _keyboard(watchdog, driver, speed_deg_s: float = 60.0):
    from .neck_keyboard import NeckKeyboard

    now = driver.state()
    keys = NeckKeyboard(watchdog, driver.limits_rad(), speed_deg_s, start=(now["yaw"], now["pitch"]))
    return keys, "click the viewport; arrows turn the neck, Home centers"

def _ros2_target(watchdog, driver):
    from .neck_ros2 import TOPIC, NeckRos2
    from .protocol import ROBOT_HOLD_S

    return NeckRos2(watchdog, driver.limits_rad(), link_timeout_s=ROBOT_HOLD_S, state=driver.state), f"listening on {TOPIC}"

INPUTS = {"keys": _keyboard, "ros2_target": _ros2_target}

def start(robot_path: str = ROBOT_PATH, source: str = "keys", **options):
    global _runtime
    import carb
    import omni.usd

    from .protocol import ROBOT_CENTER_S, ROBOT_HOLD_S
    from .sim_neck_driver import SimNeckDriver
    from .watchdog import Watchdog

    # reject a typo before stopping the run that already works
    build = INPUTS.get(source)
    if build is None:
        raise ValueError(f"source must be one of {sorted(INPUTS)}, got {source!r}")
    _release(center=False)
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open the robot scene first")
    watchdog = Watchdog(ROBOT_HOLD_S, ROBOT_CENTER_S)
    driver = SimNeckDriver(stage, neck_config(robot_path), watchdog)
    driver.start()
    # if the input fails to build or start, don't leave the driver running
    try:
        source_input, hint = build(watchdog, driver, **options)
        source_input.start()
    except Exception:
        driver.close(center=False)
        raise
    _runtime = (driver, source_input)
    carb.log_warn(f"NECK ({source}): {hint}. neck.stop() to end.")
    return driver


def stop(center: bool = True) -> None:
    _release(center=center)

def _release(center: bool) -> None:
    # Drop the current run, if any.
    global _runtime
    if _runtime is None:
        return
    driver, source_input = _runtime
    _runtime = None
    source_input.stop()
    driver.close(center=center)
