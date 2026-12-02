"""Coordinate typed sensors through validation, startup, reading, and cleanup."""

import math

from pxr import Sdf, UsdGeom

from .rgb_depth_sensor import RgbDepthSensor
from .rotary_lidar_sensor import RotaryLidarSensor
from .sensor import Sensor
from .sensor_config import RgbDepthSettings, RotaryLidarSettings, SensorConfig, StereoSettings
from .sensor_usd import SceneTransaction
from .stereo_rgb_sensor import StereoRgbSensor


SENSOR_TYPES = {
    RgbDepthSettings: RgbDepthSensor,
    StereoSettings: StereoRgbSensor,
    RotaryLidarSettings: RotaryLidarSensor,
}


class SensorManager:
    def __init__(self, stage, config: SensorConfig, robot_path=None):
        self.stage = stage
        self.config = config
        self.robot_path = config.robot_path if robot_path is None else robot_path
        self.devices: list[Sensor] = [SENSOR_TYPES[type(settings)](settings) for settings in config.devices]
        self.running = False
        self.validated = False
        self.subscription = None
        self.cleanup_errors = []

    # region Named outputs shared with callers and the ROS adapter

    @property
    def outputs(self):
        return {name: output for device in self.devices for name, output in device.outputs.items()}

    @property
    def paths(self):
        return {name: output.path for name, output in self.outputs.items()}

    @property
    def settings(self):
        return {name: output.settings for name, output in self.outputs.items()}

    @property
    def products(self):
        return {name: product for device in self.devices for name, product in device.products.items()}

    # endregion

    def validate(self):
        """Check all devices and cross-device collisions before changing the scene."""
        self.validated = False
        units = float(UsdGeom.GetStageMetersPerUnit(self.stage))
        if not math.isfinite(units) or units <= 0:
            raise ValueError("Invalid stage metersPerUnit")
        if UsdGeom.GetStageUpAxis(self.stage) != UsdGeom.Tokens.z:
            raise ValueError("Expected a Z-up scene")
        path = Sdf.Path(self.robot_path)
        if not path.IsAbsolutePath() or not path.IsPrimPath():
            raise ValueError("robot_path must be an absolute USD prim path")
        self.robot = self.stage.GetPrimAtPath(path)
        if not self.robot:
            raise RuntimeError(f"Robot not found at {path}")
        names, paths = set(), set()
        for device in self.devices:
            device.validate(self.stage, self.robot)
            for name, output in device.outputs.items():
                path = Sdf.Path(output.path)
                if name in names or path in paths:
                    raise ValueError(f"Duplicate sensor output name or destination: {name} at {output.path}")
                if any(path.HasPrefix(existing) or existing.HasPrefix(path) for existing in paths):
                    raise ValueError(f"Overlapping sensor destinations: {output.path}")
                names.add(name)
                paths.add(path)
        self.validated = True

    def start(self, *, attach_readers=True, on_stage_close=None):
        """Start once. On failure, release attempted devices and restore scene edits."""
        if self.running:
            raise RuntimeError("Sensor manager is already running")
        if self.cleanup_errors:
            raise RuntimeError("Retry close() before starting a manager with unreleased readers")
        if not self.validated:
            self.validate()
        attempted = []
        with SceneTransaction(self.stage):
            try:
                for device in self.devices:
                    attempted.append(device)
                    device.start(self.stage, self.robot, attach_readers=attach_readers)
                if on_stage_close is not None:
                    import omni.usd

                    def stage_event(event):
                        if event.type == int(omni.usd.StageEventType.CLOSING):
                            on_stage_close()

                    self.subscription = omni.usd.get_context().get_stage_event_stream().create_subscription_to_pop(
                        stage_event, name="G1 sensor manager stage cleanup"
                    )
            except BaseException as error:
                # Interruptions need the same resource cleanup as startup errors.
                self.validated = False
                self.subscription = None
                self.cleanup_errors = self._close_devices(attempted)
                for cleanup_error in self.cleanup_errors:
                    error.add_note(f"Reader cleanup also failed: {cleanup_error}")
                raise
        self.running = True
        return self

    def read(self):
        return {name: data for device in self.devices for name, data in device.read().items()}

    def _close_devices(self, devices):
        errors = []
        for device in reversed(devices):
            try:
                device.close()
            except Exception as error:
                errors.append(error)
        return errors

    def close(self):
        """Stop readers in reverse order; successful setup's session prims remain."""
        self.running = False
        self.validated = False
        self.subscription = None
        self.cleanup_errors = self._close_devices(self.devices)
        if self.cleanup_errors:
            raise ExceptionGroup("Could not close all sensors", self.cleanup_errors)
