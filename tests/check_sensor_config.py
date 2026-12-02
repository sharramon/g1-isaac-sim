"""Configuration boundary checks; run with ordinary Python, without Isaac Sim."""

import copy
import json
from pathlib import Path
import subprocess
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Scripts"))

from Sensors.sensor_config import SENSOR_CONFIG_PATH, RgbDepthSettings, RotaryLidarSettings, parse_sensor_config


class SensorConfigCheck(unittest.TestCase):
    def setUp(self):
        self.raw = json.loads(SENSOR_CONFIG_PATH.read_text())
        self.raw["sensors"]["swivel_zed"]["enabled"] = False  # tests start with the ZED off; ZED tests turn it on

    def test_parsing_is_independent_of_usd_and_keeps_input_unchanged(self):
        before = copy.deepcopy(self.raw)
        config = parse_sensor_config(self.raw)
        self.assertEqual(self.raw, before)
        self.assertIsInstance(config.devices[0], RgbDepthSettings)
        self.assertIsInstance(config.devices[1], RotaryLidarSettings)
        self.assertEqual(config.devices[0].outputs[0].resolution_px, (640, 360))
        code = "import sys; sys.path.insert(0, 'Scripts'); from Sensors.sensor_config import load_sensor_config; load_sensor_config(); assert 'pxr' not in sys.modules"
        subprocess.run([sys.executable, "-c", code], cwd=SENSOR_CONFIG_PATH.parents[1], check=True)

    def test_hardware_identity_does_not_select_implementation(self):
        raw = self.raw["sensors"].pop("front_d435")
        raw["model"] = "Another compatible ideal RGB/depth device"
        self.raw["sensors"]["rear_camera"] = raw
        device = next(device for device in parse_sensor_config(self.raw).devices if device.name == "rear_camera")
        self.assertIsInstance(device, RgbDepthSettings)

    def test_disabled_devices_need_only_enabled_false(self):
        self.raw["sensors"]["swivel_zed"] = {"enabled": False}
        self.assertEqual(len(parse_sensor_config(self.raw).devices), 2)

    def test_unsupported_enabled_mode_is_rejected_with_device_name(self):
        self.raw["sensors"]["mid360"]["simulation_mode"] = "unimplemented"
        with self.assertRaisesRegex(ValueError, "mid360.*Unsupported simulation_mode"):
            parse_sensor_config(self.raw)

    def test_camera_mode_optics_pose_and_output_errors_are_localized(self):
        changes = (
            lambda device: device.update(active_mode=None),
            lambda device: device["optics"]["rgb"].update(horizontal_fov_deg=180),
            lambda device: device.update(local_pose={"translation_m": [0, 0, 0], "rotation_wxyz": [2, 0, 0, 0]}),
            lambda device: device["outputs"]["rgb"].update(prim_name="../unrelated"),
            lambda device: device["outputs"].pop("depth"),
        )
        for change in changes:
            with self.subTest(change=change):
                raw = copy.deepcopy(self.raw)
                change(raw["sensors"]["front_d435"])
                with self.assertRaisesRegex(ValueError, "Sensor front_d435"):
                    parse_sensor_config(raw)


if __name__ == "__main__":
    unittest.main()
