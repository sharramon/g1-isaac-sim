"""Ideal stereo RGB eyes under a supplied rig frame; no stereo depth estimator."""

from pxr import Gf

from .sensor_base import SensorBase
from .sensor_usd import OPTICAL_ROTATION, configure_camera

class StereoRgbSensor(SensorBase):
    def annotator_name(self, output) -> str:
        return "rgb"
    
    def author_prims(self, stage) -> None:
        settings = self.settings
        device_rotation = Gf.Quatf(*settings.pose.rotation_wxyz)
        for output in self.outputs.values():
            side = 1 if output.settings.role == "left" else -1
            # Rig coordinates: +X forward, +Y left, +Z up.
            offset = device_rotation.Transform(Gf.Vec3f(0, side * settings.baseline_m / 2, 0))
            position = Gf.Vec3d(*settings.pose.translation_m) + Gf.Vec3d(offset)
            configure_camera(
                stage, output, optics=settings.optics, clipping_m=settings.clipping_m,
                translation_m=position, rotation=device_rotation * OPTICAL_ROTATION,
                description=f"{settings.model}: ideal stereo RGB; datasheet FOV approximation, no stereo depth estimator",
            )
        
