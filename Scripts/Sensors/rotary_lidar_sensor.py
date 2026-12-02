"""Uniform rotary lidar coverage approximation, not Livox non-repetitive sampling."""

from pxr import Gf

from .sensor_base import SensorBase
from .sensor_usd import OWNER_KEY, set_pose                        # prepare_outputs dropped


class RotaryLidarSensor(SensorBase):
    def annotator_name(self, output) -> str:
        return "IsaacExtractRTXSensorPointCloudNoAccumulator"

    def product_options(self, output) -> dict:
        return {"render_vars": ["GenericModelOutput", "RtxSensorMetadata"]}

    def author_prims(self, stage) -> None:                     # was start(stage, robot, *, attach_readers)
        settings = self.settings
        output = next(iter(self.outputs.values()))
        lidar = stage.DefinePrim(output.path, "OmniLidar")
        lidar.SetCustomDataByKey(OWNER_KEY, True)
        lidar.SetCustomDataByKey("sensorApproximation", "Uniform rotary coverage; not the Livox scan pattern")
        if not lidar.ApplyAPI("OmniSensorGenericLidarCoreAPI"):
            raise RuntimeError("Enable isaacsim.sensors.rtx before configuring lidar")
        set_pose(lidar, settings.pose.translation_m, Gf.Quatf(*settings.pose.rotation_wxyz), output)
        near, far = settings.range_m
        channels = settings.vertical_channels
        attributes = {
            "scanType": "ROTARY",
            "scanRateBaseHz": settings.output_rate_hz,
            "reportRateBaseHz": settings.reports_per_second,
            "numberOfEmitters": channels,
            "numberOfChannels": channels,
            "maxReturns": settings.max_returns,
            "nearRangeM": near,
            "farRangeM": far,
            "minReflectance": settings.min_reflectance,
            "minReflectionRangeM": settings.min_reflection_range_m,
            "rayType": settings.ray_type,
            "rangeAccuracyM": settings.range_accuracy_m,
            "azimuthErrorStd": settings.azimuth_error_std_deg,
            "elevationErrorStd": settings.elevation_error_std_deg,
            "outputFrameOfReference": settings.output_frame_of_reference,
            "auxOutputType": settings.aux_output_type,
        }
        for name, value in attributes.items():
            if not lidar.GetAttribute("omni:sensor:Core:" + name).Set(value):
                raise RuntimeError(f"Could not set lidar attribute: {name}")
        lower, upper = settings.elevation_deg
        emitters = {
            "azimuthDeg": [0.0] * channels,
            "elevationDeg": [lower + (upper - lower) * i / (channels - 1) for i in range(channels)],
            "fireTimeNs": [0] * channels,
            "channelId": list(range(1, channels+1)),
        }
        for name, value in emitters.items():
            if not lidar.GetAttribute("omni:sensor:Core:emitterState:s001:" + name).Set(value):
                raise RuntimeError(f"Could not set lidar emitter attribute: {name}")