"""GUI entry points for configured sensors. Device behaviour lives in sensor classes."""

from .sensor_config import SENSOR_CONFIG_PATH, RotaryLidarSettings, SensorConfig, load_sensor_config
from .sensor_manager import SensorManager
from .sensor_usd import OWNER_KEY


_runtime = None


def configure(stage, sensor_config: SensorConfig, robot_path=None):
    """Author configured sensors without GPU readers or saving the scene."""
    manager = SensorManager(stage, sensor_config, robot_path)
    manager.start(attach_readers=False)
    return manager.paths


def stream_settings(config: SensorConfig):
    """Named typed output settings, also available without a USD stage."""
    return {output.name: output for device in config.devices for output in device.outputs}


def start(robot_path=None, config_path=SENSOR_CONFIG_PATH):
    """Parse, validate, replace previous readers, then start the new manager."""
    global _runtime
    config = load_sensor_config(config_path)
    import carb
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension

    if any(isinstance(settings, RotaryLidarSettings) for settings in config.devices):
        enable_extension("isaacsim.sensors.rtx")
        import isaacsim.sensors.rtx
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open your robot scene first")
    manager = SensorManager(stage, config, robot_path)
    manager.validate()
    stop()
    try:
        manager.start(on_stage_close=stop)
    except Exception:
        # Retain failed cleanup handles so stop() can be retried.
        _runtime = manager if manager.cleanup_errors else None
        raise
    _runtime = manager
    for name, path in manager.paths.items():
        carb.log_warn(f"G1 SENSORS: {name} attached at {path}")
    carb.log_warn("G1 SENSORS: configured rates are requests; acquisition follows rendering cadence")
    return manager


def stop():
    """Release all readers; retain successful setup's sensor prims in the session."""
    global _runtime
    if _runtime is not None:
        _runtime.close()
        _runtime = None
