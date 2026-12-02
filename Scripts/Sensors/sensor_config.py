"""Read schema-3 JSON into settings. This module needs no USD or Isaac Sim."""

from dataclasses import dataclass
import json
import math
from pathlib import Path
import re


SENSOR_CONFIG_PATH = Path(__file__).resolve().parents[2] / "config" / "g1_sensors.json"


# region Settings consumed by sensors, independent of JSON nesting

@dataclass(frozen=True)
class Pose:
    translation_m: tuple = (0.0, 0.0, 0.0)
    rotation_wxyz: tuple = (1.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Optics:
    focal_length_m: float
    horizontal_fov_deg: float


@dataclass(frozen=True)
class OutputSettings:
    name: str
    role: str
    kind: str
    prim_name: str
    resolution_px: tuple[int, int]
    ros_topic: str | None
    camera_info_topic: str | None


@dataclass(frozen=True)
class DeviceSettings:
    name: str
    model: str
    mount_link: str
    pose: Pose
    outputs: tuple[OutputSettings, ...]
    output_rate_hz: float


@dataclass(frozen=True)
class RgbDepthSettings(DeviceSettings):
    rgb_optics: Optics
    depth_optics: Optics
    rgb_clipping_m: tuple[float, float]
    depth_clipping_m: tuple[float, float]


@dataclass(frozen=True)
class StereoSettings(DeviceSettings):
    optics: Optics
    clipping_m: tuple[float, float]
    baseline_m: float


@dataclass(frozen=True)
class RotaryLidarSettings(DeviceSettings):
    range_m: tuple[float, float]
    elevation_deg: tuple[float, float]
    reports_per_second: int
    vertical_channels: int
    max_returns: int
    min_reflectance: float
    min_reflection_range_m: float
    ray_type: str
    range_accuracy_m: float
    azimuth_error_std_deg: float
    elevation_error_std_deg: float
    output_frame_of_reference: str
    aux_output_type: str


@dataclass(frozen=True)
class SensorConfig:
    robot_path: str
    devices: tuple[RgbDepthSettings | StereoSettings | RotaryLidarSettings, ...]

# endregion

# region Shared configuration concepts

def _pose(raw):
    if raw is None:
        return Pose()
    translation = tuple(raw["translation_m"])
    rotation = tuple(raw["rotation_wxyz"])
    if len(translation) != 3 or len(rotation) != 4:
        raise ValueError("local_pose requires 3 translation and 4 quaternion values")
    if not all(math.isfinite(value) for value in translation + rotation):
        raise ValueError("local_pose values must be finite")
    if not math.isclose(sum(value * value for value in rotation), 1.0, abs_tol=1e-5):
        raise ValueError("rotation_wxyz must be a unit quaternion")
    return Pose(translation, rotation)


def _optics(raw):
    if raw["model"] != "ideal_pinhole":
        raise ValueError("Only ideal_pinhole optics are implemented")
    focal, fov = raw["focal_length_m"], raw["horizontal_fov_deg"]
    if not math.isfinite(focal) or focal <= 0 or not math.isfinite(fov) or not 0 < fov < 180:
        raise ValueError("Optics require a positive focal length and FOV between 0 and 180 degrees")
    return Optics(focal, fov)


def _image_mode(raw):
    active = raw["active_mode"]
    if active not in raw["supported_modes"]:
        raise ValueError("Choose a valid camera active_mode")
    mode = raw["supported_modes"][active]
    resolution = tuple(mode["resolution_px"])
    if len(resolution) != 2 or any(type(value) is not int or value <= 0 for value in resolution):
        raise ValueError("resolution_px must contain two positive integers")
    rate = mode["output_rate_hz"]
    if not math.isfinite(rate) or rate <= 0:
        raise ValueError("output_rate_hz must be positive and finite")
    return mode, resolution, rate


def _outputs(raw, roles, resolution):
    """Give configured output identities to a behaviour's supported output roles."""
    if set(raw) != set(roles):
        raise ValueError(f"outputs must define exactly these roles: {', '.join(roles)}")
    outputs = []
    for role, kind in roles.items():
        entry = raw[role]
        for field in ("name", "prim_name"):
            if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", entry[field]):
                raise ValueError(f"Output {field} must be a simple identifier")
        topic, info = entry.get("ros_topic"), entry.get("camera_info_topic")
        if info is not None and (kind == "lidar" or topic is None):
            raise ValueError("camera_info_topic requires a camera ros_topic")
        for value in (topic, info):
            if value is not None and (not isinstance(value, str) or not value.startswith("/") or " " in value):
                raise ValueError("ROS topics must be absolute names without spaces")
        outputs.append(OutputSettings(entry["name"], role, kind, entry["prim_name"], resolution, topic, info))
    return tuple(outputs)


def _clipping(raw):
    near, far = raw
    if not math.isfinite(near) or not math.isfinite(far) or not 0 < near < far:
        raise ValueError("Range must contain finite distances with 0 < near < far")
    return near, far

# endregion

# region One parser per supported behaviour

def parse_rgb_depth(name, raw):
    mode, resolution, rate = _image_mode(raw)
    near, far = raw["depth_range_m"]
    depth = _clipping((mode.get("depth_min_m", near), far))
    return RgbDepthSettings(
        name=name, model=raw["model"], mount_link=raw["mount_link"], pose=_pose(raw["local_pose"]),
        outputs=_outputs(raw["outputs"], {"rgb": "rgb", "depth": "depth"}, resolution), output_rate_hz=rate,
        rgb_optics=_optics(raw["optics"]["rgb"]), depth_optics=_optics(raw["optics"]["depth"]),
        rgb_clipping_m=_clipping(raw["rgb_clipping_range_m"]), depth_clipping_m=depth,
    )


def parse_stereo(name, raw):
    if raw["local_pose"] is None:
        raise ValueError("Set local_pose before enabling the stereo camera")
    _, resolution, rate = _image_mode(raw)
    baseline = raw["hardware_reference"]["stereo_baseline_m"]
    if not math.isfinite(baseline) or baseline <= 0:
        raise ValueError("stereo_baseline_m must be positive and finite")
    return StereoSettings(
        name=name, model=raw["model"], mount_link=raw["mount_link"], pose=_pose(raw["local_pose"]),
        outputs=_outputs(raw["outputs"], {"left": "rgb", "right": "rgb"}, resolution), output_rate_hz=rate,
        optics=_optics(raw["optics"]), clipping_m=_clipping(raw["rgb_clipping_range_m"]), baseline_m=baseline,
    )


def parse_rotary_lidar(name, raw):
    channels = raw["vertical_channels"]
    if type(channels) is not int or channels < 2:
        raise ValueError("vertical_channels must be an integer of at least 2")
    for field in ("reports_per_second", "max_returns", "nominal_scan_hz"):
        if type(raw[field]) is not int or raw[field] <= 0:
            raise ValueError(f"{field} must be a positive integer")
    for field in ("nominal_scan_hz", "min_reflectance", "min_reflection_range_m", "range_accuracy_m",
                  "azimuth_error_std_deg", "elevation_error_std_deg"):
        if not math.isfinite(raw[field]) or raw[field] < 0:
            raise ValueError(f"{field} must be nonnegative and finite")
    if raw["nominal_scan_hz"] == 0:
        raise ValueError("nominal_scan_hz must be positive")
    if raw["ray_type"] not in {"IDEALIZED", "GAUSSIAN_BEAM", "UNIFORM_BEAM"}:
        raise ValueError("Unknown lidar ray_type")
    if raw["aux_output_type"] not in {"NONE", "BASIC", "EXTRA", "FULL"}:
        raise ValueError("Unknown lidar aux_output_type")
    if raw["output_frame_of_reference"] != "SENSOR":
        raise ValueError("This reader/ROS pipeline requires lidar output_frame_of_reference SENSOR")
    lower, upper = raw["elevation_deg"]
    if not math.isfinite(lower) or not math.isfinite(upper) or not -90 <= lower < upper <= 90:
        raise ValueError("elevation_deg must increase within -90 to 90 degrees")
    return RotaryLidarSettings(
        name=name, model=raw["model"], mount_link=raw["mount_link"], pose=_pose(raw["local_pose"]),
        outputs=_outputs(raw["outputs"], {"points": "lidar"}, (128, 128)), output_rate_hz=raw["nominal_scan_hz"],
        range_m=_clipping(raw["range_m"]), elevation_deg=(lower, upper), reports_per_second=raw["reports_per_second"],
        vertical_channels=channels, max_returns=raw["max_returns"], min_reflectance=raw["min_reflectance"],
        min_reflection_range_m=raw["min_reflection_range_m"], ray_type=raw["ray_type"],
        range_accuracy_m=raw["range_accuracy_m"], azimuth_error_std_deg=raw["azimuth_error_std_deg"],
        elevation_error_std_deg=raw["elevation_error_std_deg"],
        output_frame_of_reference=raw["output_frame_of_reference"], aux_output_type=raw["aux_output_type"],
    )


PARSERS = {
    "ideal_rgb_depth": parse_rgb_depth,
    "stereo_rgb": parse_stereo,
    "rotary_coverage_approximation": parse_rotary_lidar,
}


def parse_sensor_config(raw):
    """Select parsers at the JSON boundary; disabled entries need no setup values."""
    if not isinstance(raw, dict):
        raise ValueError("Sensor config must be a JSON object")
    if raw.get("schema_version") != 3:
        raise ValueError("Expected sensor config schema_version 3")
    if not isinstance(raw.get("robot_path"), str) or not raw["robot_path"].startswith("/"):
        raise ValueError("robot_path must be an absolute USD prim path")
    if not isinstance(raw.get("sensors"), dict):
        raise ValueError("sensors must be a dictionary of named device entries")
    devices = []
    for name, entry in raw["sensors"].items():
        try:
            if type(entry["enabled"]) is not bool:
                raise ValueError("enabled must be true or false")
            if not entry["enabled"]:
                continue
            mode = entry["simulation_mode"]
            if mode not in PARSERS:
                raise ValueError(f"Unsupported simulation_mode: {mode}")
            if not isinstance(entry["mount_link"], str) or not entry["mount_link"]:
                raise ValueError("Set mount_link before enabling the sensor")
            devices.append(PARSERS[mode](name, entry))
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"Sensor {name}: {error}") from error
    return SensorConfig(raw["robot_path"], tuple(devices))


def load_sensor_config(config_path=SENSOR_CONFIG_PATH):
    with Path(config_path).open(encoding="utf-8") as file:
        return parse_sensor_config(json.load(file))

# endregion
