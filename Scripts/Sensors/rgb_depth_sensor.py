"""An ideal RGB/depth device; hardware identity and output names come from settings."""

from pxr import Gf

from .sensor_base import SensorBase
from .sensor_usd import OPTICAL_ROTATION, configure_camera


class RgbDepthSensor(SensorBase):
    def annotator_name(self, output) -> str:
        return "rgb" if output.settings.role == "rgb" else "distance_to_image_plane"
    
    def author_prims(self, stage) -> None:
        settings = self.settings
        rotation = Gf.Quatf(*settings.pose.rotation_wxyz) * OPTICAL_ROTATION
        for output in self.outputs.values():
            is_rgb = output.settings.role == "rgb"
            configure_camera(
                stage, output,
                optics=settings.rgb_optics if is_rgb else settings.depth_optics,
                clipping_m=settings.rgb_clipping_m if is_rgb else settings.depth_clipping_m,
                translation_m=settings.pose.translation_m, rotation=rotation,
                description=f"{settings.model}: ideal RGB and rendered depth; no active-IR stereo processing",
            )
