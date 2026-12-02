"""Check sensor placement with real USD schemas, without launching Isaac Sim."""

import sys
import json
import math
import unittest
import tempfile
from unittest.mock import patch
from types import SimpleNamespace
from pathlib import Path

extscache = Path(sys.prefix) / "lib/python3.11/site-packages/isaacsim/extscache"
sys.path.insert(0, str(next(extscache.glob("omni.usd.libs-*"))))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Scripts"))

from pxr import Gf, Plug, Usd, UsdGeom
from Sensors import g1_sensors
from Sensors.sensor_config import parse_sensor_config
from Sensors.sensor_manager import SensorManager

Plug.Registry().RegisterPlugins(str(next(extscache.glob("omni.usd.schema.omni_sensors-*")) / "usd_plugins"))


class SensorPlacementCheck(unittest.TestCase):
    def setUp(self):
        self.config = json.loads(g1_sensors.SENSOR_CONFIG_PATH.read_text())
        self.config["sensors"]["swivel_zed"]["enabled"] = False  # tests start with the ZED off; ZED tests turn it on

    def stage(self, units):
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(stage, units)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        robot = UsdGeom.Xform.Define(stage, "/World/G1_Robot")
        robot.AddTranslateOp().Set(Gf.Vec3d(2 / units, -3 / units, 0.8 / units))
        robot.AddOrientOp().Set(Gf.Quatf(Gf.Rotation(Gf.Vec3d.ZAxis(), 73).GetQuat()))
        robot.AddScaleOp().Set(Gf.Vec3f(1 / units))
        for name in ("d435_link", "mid360_link"):
            mount = UsdGeom.Xform.Define(stage, "/World/G1_Robot/" + name)
            mount.AddTranslateOp().Set(Gf.Vec3d(0.05, 0.01, 0.47))
            mount.AddOrientOp().Set(Gf.Quatf(Gf.Rotation(Gf.Vec3d.YAxis(), 48).GetQuat()))
        return stage, robot

    def test_units_mount_direction_and_repeat_setup(self):
        physical_positions = []
        for units in (1.0, 0.01):
            with self.subTest(units=units):
                stage, robot = self.stage(units)
                before = robot.GetLocalTransformation()
                paths = g1_sensors.configure(stage, parse_sensor_config(self.config))
                cache = UsdGeom.XformCache()
                camera = stage.GetPrimAtPath(paths["d435_rgb"])
                transform = cache.GetLocalToWorldTransform(camera)
                mount = cache.GetLocalToWorldTransform(camera.GetParent())
                camera_forward = transform.TransformDir(Gf.Vec3d(0, 0, -1)).GetNormalized()
                mount_forward = mount.TransformDir(Gf.Vec3d(1, 0, 0)).GetNormalized()
                self.assertLess((camera_forward - mount_forward).GetLength(), 1e-5)
                self.assertLess((transform.ExtractTranslation() - mount.ExtractTranslation()).GetLength(), 1e-5)
                self.assertAlmostEqual(transform.TransformDir(Gf.Vec3d.XAxis()).GetLength(), 1, places=5)
                physical_positions.append(transform.ExtractTranslation() * units)
                self.assertEqual(before, robot.GetLocalTransformation())
                self.assertEqual(paths, g1_sensors.configure(stage, parse_sensor_config(self.config)))
                self.assertEqual(len([p for p in stage.Traverse() if p.GetTypeName() == "Camera"]), 2)
                self.assertAlmostEqual(UsdGeom.Camera(camera).GetClippingRangeAttr().Get()[0] * units, 0.1, places=5)
        self.assertLess((physical_positions[0] - physical_positions[1]).GetLength(), 1e-5)

    def test_lidar_emitter_arrays_and_sampling_budget(self):
        stage, _ = self.stage(1.0)
        prim = stage.GetPrimAtPath(g1_sensors.configure(stage, parse_sensor_config(self.config))["lidar"])
        self.assertTrue(prim.HasAPI("OmniSensorGenericLidarCoreAPI"))
        read = lambda name: prim.GetAttribute("omni:sensor:Core:" + name).Get()
        count = read("numberOfEmitters")
        for name in ("azimuthDeg", "elevationDeg", "fireTimeNs", "channelId"):
            self.assertEqual(len(read("emitterState:s001:" + name)), count)
        # RTX lidar rejects the whole profile unless channel IDs run 1..numberOfChannels.
        self.assertEqual(list(read("emitterState:s001:channelId")), list(range(1, read("numberOfChannels") + 1)))
        self.assertEqual(count * read("reportRateBaseHz"), 200000)
        elevations = read("emitterState:s001:elevationDeg")
        self.assertEqual((min(elevations), max(elevations)), (-7, 52))

    def test_camera_projection_and_depth_limit_follow_config(self):
        camera_config = self.config["sensors"]["front_d435"]
        camera_config["active_mode"] = "1280x720_30fps"
        camera_config["optics"]["rgb"].update(focal_length_m=0.005, horizontal_fov_deg=75)
        for units in (1.0, 0.01):
            with self.subTest(units=units):
                stage, _ = self.stage(units)
                paths = g1_sensors.configure(stage, parse_sensor_config(self.config))
                rgb = UsdGeom.Camera(stage.GetPrimAtPath(paths["d435_rgb"]))
                focal = rgb.GetFocalLengthAttr().Get()
                aperture = rgb.GetHorizontalApertureAttr().Get()
                vertical = rgb.GetVerticalApertureAttr().Get()
                self.assertAlmostEqual(focal / 1000, 0.005, places=6)
                self.assertAlmostEqual(math.degrees(2 * math.atan(aperture / (2 * focal))), 75, places=5)
                self.assertAlmostEqual(aperture / vertical, 1280 / 720, places=5)
                depth = UsdGeom.Camera(stage.GetPrimAtPath(paths["d435_depth"]))
                self.assertAlmostEqual(depth.GetClippingRangeAttr().Get()[0] * units, 0.28, places=5)

    def test_colour_cameras_see_at_least_200_m(self):
        # Colour cameras must not inherit a depth sensor's range as their far clip.
        zed = self.config["sensors"]["swivel_zed"]
        zed.update(enabled=True, mount_link="d435_link")  # the test stage has no neck
        for units in (1.0, 0.01):
            with self.subTest(units=units):
                stage, _ = self.stage(units)
                paths = g1_sensors.configure(stage, parse_sensor_config(self.config))
                for name in ("d435_rgb", "zed_left", "zed_right"):
                    far = UsdGeom.Camera(stage.GetPrimAtPath(paths[name])).GetClippingRangeAttr().Get()[1]
                    self.assertGreaterEqual(far * units, 200 - 1e-6, name)

    def test_unrelated_prim_is_not_overwritten(self):
        stage, _ = self.stage(1.0)
        path = "/World/G1_Robot/d435_link/g1_rgb"
        stage.DefinePrim(path, "Xform")
        with self.assertRaisesRegex(RuntimeError, "unrelated prim"):
            g1_sensors.configure(stage, parse_sensor_config(self.config))
        self.assertEqual(stage.GetPrimAtPath(path).GetTypeName(), "Xform")


    def test_marked_prim_with_wrong_schema_is_not_overwritten(self):
        for mount, sensor, wrong_type in (
            ("d435_link", "g1_rgb", "OmniLidar"),
            ("d435_link", "g1_depth", "Xform"),
            ("mid360_link", "g1_lidar", "Camera"),
        ):
            with self.subTest(sensor=sensor):
                stage, _ = self.stage(1.0)
                path = f"/World/G1_Robot/{mount}/{sensor}"
                prim = stage.DefinePrim(path, wrong_type)
                prim.SetCustomDataByKey(g1_sensors.OWNER_KEY, True)
                before = stage.GetRootLayer().ExportToString()
                with self.assertRaisesRegex(RuntimeError, "unrelated prim"):
                    g1_sensors.configure(stage, parse_sensor_config(self.config))
                self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    def test_unmarked_camera_is_not_claimed(self):
        stage, _ = self.stage(1.0)
        UsdGeom.Camera.Define(stage, "/World/G1_Robot/d435_link/g1_rgb")
        before = stage.GetRootLayer().ExportToString()
        with self.assertRaisesRegex(RuntimeError, "unrelated prim"):
            g1_sensors.configure(stage, parse_sensor_config(self.config))
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    def enable_zed(self):
        zed = self.config["sensors"]["swivel_zed"]
        zed.update(enabled=True, mount_link="zed_swivel", active_mode="1280x720_60fps",
                   local_pose={"translation_m": [0.02, 0.03, 0.04], "rotation_wxyz": [1, 0, 0, 0]})

    def test_zed_baseline_and_swivel_motion_in_both_stage_units(self):
        self.enable_zed()
        for units in (1.0, 0.01):
            with self.subTest(units=units):
                stage, _ = self.stage(units)
                mount = UsdGeom.Xform.Define(stage, "/World/G1_Robot/zed_swivel")
                orient = mount.AddOrientOp()
                orient.Set(Gf.Quatf(1, 0, 0, 0))
                paths = g1_sensors.configure(stage, parse_sensor_config(self.config))
                cache = UsdGeom.XformCache()
                left = stage.GetPrimAtPath(paths["zed_left"])
                right = stage.GetPrimAtPath(paths["zed_right"])
                first = cache.GetLocalToWorldTransform(left).ExtractTranslation()
                baseline = (first - cache.GetLocalToWorldTransform(right).ExtractTranslation()).GetLength() * units
                self.assertAlmostEqual(baseline, 0.063, places=6)
                self.assertEqual(left.GetParent(), mount.GetPrim())
                self.assertEqual(len([prim for prim in stage.Traverse() if prim.IsA(UsdGeom.Camera)]), 4)
                orient.Set(Gf.Quatf(Gf.Rotation(Gf.Vec3d.ZAxis(), 90).GetQuat()))
                cache.Clear()
                moved = cache.GetLocalToWorldTransform(left).ExtractTranslation()
                self.assertGreater((moved - first).GetLength() * units, 0.001)
                rotated_baseline = (moved - cache.GetLocalToWorldTransform(right).ExtractTranslation()).GetLength() * units
                self.assertAlmostEqual(rotated_baseline, 0.063, places=6)

    def test_missing_swivel_mount_is_rejected_before_other_devices_are_created(self):
        self.enable_zed()
        stage, _ = self.stage(1.0)
        before = stage.GetRootLayer().ExportToString()
        with self.assertRaisesRegex(RuntimeError, "zed_swivel"):
            g1_sensors.configure(stage, parse_sensor_config(self.config))
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    def test_invalid_modes_and_channels_leave_stage_unchanged(self):
        for device, key, value in (("front_d435", "active_mode", None),
                                    ("lidar", "vertical_channels", 1),
                                    ("lidar", "vertical_channels", 2.5)):
            with self.subTest(key=key, value=value):
                self.config = json.loads(g1_sensors.SENSOR_CONFIG_PATH.read_text())
                target = self.config["sensors"]["mid360"] if device == "lidar" else self.config["sensors"][device]
                target[key] = value
                stage, _ = self.stage(1.0)
                before = stage.GetRootLayer().ExportToString()
                with self.assertRaises(ValueError):
                    g1_sensors.configure(stage, parse_sensor_config(self.config))
                self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    def test_bad_json_does_not_stop_existing_readers(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.json"
            path.write_text("{not valid JSON")
            with patch.object(g1_sensors, "stop") as stop:
                with self.assertRaises(ValueError):
                    g1_sensors.start(config_path=path)
                stop.assert_not_called()

    def test_lidar_arrays_follow_configured_channel_count(self):
        self.config["sensors"]["mid360"].update(vertical_channels=7, elevation_deg=[-5, 35])
        stage, _ = self.stage(1.0)
        paths = g1_sensors.configure(stage, parse_sensor_config(self.config))
        prim = stage.GetPrimAtPath(paths["lidar"])
        elevations = prim.GetAttribute("omni:sensor:Core:emitterState:s001:elevationDeg").Get()
        self.assertEqual(len(elevations), 7)
        self.assertEqual((elevations[0], elevations[-1]), (-5, 35))

    def test_readers_use_each_devices_selected_resolution(self):
        self.enable_zed()
        stage, _ = self.stage(1.0)
        UsdGeom.Xform.Define(stage, "/World/G1_Robot/zed_swivel")
        paths = g1_sensors.configure(stage, parse_sensor_config(self.config))
        streams = SensorManager(stage, parse_sensor_config(self.config))
        calls = []
        def render_product(path, resolution, **kwargs):
            calls.append((path, resolution))
            return SimpleNamespace(path="/Render/" + path.rsplit("/", 1)[-1], destroy=lambda: None)
        class Annotator:
            def attach(self, paths):
                pass
            def detach(self):
                pass
        replicator = SimpleNamespace(create=SimpleNamespace(render_product=render_product),
            AnnotatorRegistry=SimpleNamespace(get_annotator=lambda *args, **kwargs: Annotator()))
        usd_module = SimpleNamespace(get_context=lambda: SimpleNamespace(
            get_stage_event_stream=lambda: SimpleNamespace(create_subscription_to_pop=lambda *args, **kwargs: None)))
        omni = SimpleNamespace(replicator=SimpleNamespace(core=replicator), usd=usd_module)
        with patch.dict(sys.modules, {"omni": omni, "omni.replicator": omni.replicator,
                                     "omni.replicator.core": replicator, "omni.usd": usd_module}):
            streams.start()
        resolutions = dict(calls)
        self.assertEqual(resolutions[paths["d435_rgb"]], (640, 360))
        self.assertEqual(resolutions[paths["d435_depth"]], (640, 360))
        self.assertEqual(resolutions[paths["zed_left"]], (1280, 720))
        self.assertEqual(resolutions[paths["zed_right"]], (1280, 720))
        self.assertEqual(set(streams.products), set(paths))
        streams.close()


if __name__ == "__main__":
    unittest.main()
