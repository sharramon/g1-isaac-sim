"""Exercise real USD rollback with a fake render API and injected resource failures."""

import copy
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

extscache = Path(sys.prefix) / "lib/python3.11/site-packages/isaacsim/extscache"
sys.path.insert(0, str(next(extscache.glob("omni.usd.libs-*"))))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Scripts"))

from pxr import Plug, Usd, UsdGeom
from Sensors import g1_sensors
from Sensors.sensor_config import SENSOR_CONFIG_PATH, parse_sensor_config
from Sensors.sensor_manager import SensorManager

Plug.Registry().RegisterPlugins(str(next(extscache.glob("omni.usd.schema.omni_sensors-*")) / "usd_plugins"))


class RenderAPI:
    """Track resource acquisition/release at the same boundaries as Replicator."""

    def __init__(self, fail_attach=None, fail_destroy_once=None):
        self.fail_attach = fail_attach
        self.fail_destroy_once = fail_destroy_once
        self.events = []
        self.active_products = set()
        self.active_annotators = set()

    def render_product(self, path, resolution, **options):
        name = path.rsplit("/", 1)[-1]
        self.active_products.add(name)
        self.events.append(("create", name))

        def destroy():
            self.events.append(("destroy", name))
            if self.fail_destroy_once == name:
                self.fail_destroy_once = None
                raise RuntimeError("injected destroy failure")
            self.active_products.discard(name)

        return SimpleNamespace(path="/Render/" + name, destroy=destroy)

    def get_annotator(self, *args, **kwargs):
        api = self

        class Annotator:
            def attach(self, paths):
                self.name = paths[0].rsplit("/", 1)[-1]
                api.active_annotators.add(self.name)
                api.events.append(("attach", self.name))
                if self.name == api.fail_attach:
                    raise RuntimeError("injected attach failure")

            def detach(self):
                api.events.append(("detach", self.name))
                api.active_annotators.discard(self.name)

            def get_data(self):
                return self.name + " data"

        return Annotator()

    def modules(self):
        rep = SimpleNamespace(create=SimpleNamespace(render_product=self.render_product),
                              AnnotatorRegistry=SimpleNamespace(get_annotator=self.get_annotator))
        omni = SimpleNamespace(replicator=SimpleNamespace(core=rep))
        return {"omni": omni, "omni.replicator": omni.replicator, "omni.replicator.core": rep}


class SensorLifecycleCheck(unittest.TestCase):
    def setUp(self):
        self.raw = json.loads(SENSOR_CONFIG_PATH.read_text())
        self.raw["sensors"]["swivel_zed"]["enabled"] = False  # tests start with the ZED off; ZED tests turn it on
        self.stage = Usd.Stage.CreateInMemory()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        for path in ("/World/G1_Robot", "/World/G1_Robot/d435_link", "/World/G1_Robot/mid360_link", "/World/KeepMe"):
            UsdGeom.Xform.Define(self.stage, path)

    def manager(self):
        return SensorManager(self.stage, parse_sensor_config(self.raw))

    def test_partial_failure_releases_failing_device_then_previous_devices(self):
        before = self.stage.Flatten().ExportToString()
        api = RenderAPI(fail_attach="g1_lidar")
        manager = self.manager()
        with patch.dict(sys.modules, api.modules()):
            with self.assertRaisesRegex(RuntimeError, "injected attach failure"):
                manager.start()
        self.assertEqual(self.stage.Flatten().ExportToString(), before)
        self.assertEqual(list(self.stage.GetSessionLayer().subLayerPaths), [])
        self.assertFalse(api.active_products)
        self.assertFalse(api.active_annotators)
        destroyed = [name for event, name in api.events if event == "destroy"]
        self.assertEqual(destroyed, ["g1_lidar", "g1_depth", "g1_rgb"])

    def test_failed_restart_restores_prior_sensor_opinions_and_unrelated_objects(self):
        g1_sensors.configure(self.stage, parse_sensor_config(self.raw))
        camera = UsdGeom.Camera(self.stage.GetPrimAtPath("/World/G1_Robot/d435_link/g1_rgb"))
        before = self.stage.Flatten().ExportToString()
        layers = list(self.stage.GetSessionLayer().subLayerPaths)
        self.raw["sensors"]["front_d435"]["optics"]["rgb"]["focal_length_m"] = 0.009
        api = RenderAPI(fail_attach="g1_lidar")
        with patch.dict(sys.modules, api.modules()):
            with self.assertRaisesRegex(RuntimeError, "injected attach failure"):
                self.manager().start()
        self.assertEqual(self.stage.Flatten().ExportToString(), before)
        self.assertEqual(list(self.stage.GetSessionLayer().subLayerPaths), layers)
        self.assertAlmostEqual(camera.GetFocalLengthAttr().Get(), 4.0, places=4)

    def test_cleanup_failure_does_not_skip_other_devices_or_hide_startup_error(self):
        api = RenderAPI(fail_attach="g1_lidar", fail_destroy_once="g1_lidar")
        manager = self.manager()
        with patch.dict(sys.modules, api.modules()):
            with self.assertRaisesRegex(RuntimeError, "injected attach failure") as raised:
                manager.start()
        self.assertTrue(raised.exception.__notes__)
        self.assertEqual(api.active_products, {"g1_lidar"})
        self.assertFalse(api.active_annotators)
        self.assertFalse(self.stage.GetPrimAtPath("/World/G1_Robot/d435_link/g1_rgb"))
        manager.close()  # Failed handles remain available for a retry.
        self.assertFalse(api.active_products)

    def test_successful_reads_close_and_restart_reuse_one_session_layer(self):
        api = RenderAPI()
        with patch.dict(sys.modules, api.modules()):
            manager = self.manager().start()
            self.assertEqual(manager.read(), {"d435_rgb": "g1_rgb data", "d435_depth": "g1_depth data", "lidar": "g1_lidar data"})
            manager.close()
            manager.close()
            self.assertFalse(api.active_products)
            self.assertTrue(self.stage.GetPrimAtPath(manager.paths["d435_rgb"]))
            self.manager().start().close()
        self.assertEqual(len(self.stage.GetSessionLayer().subLayerPaths), 1)

    def test_interrupted_startup_releases_prior_readers_and_restores_scene(self):
        api = RenderAPI()
        manager = self.manager()
        before = self.stage.Flatten().ExportToString()
        with patch.dict(sys.modules, api.modules()):
            with patch.object(manager.devices[-1], "start", side_effect=KeyboardInterrupt):
                with self.assertRaises(KeyboardInterrupt):
                    manager.start()
        self.assertFalse(api.active_products)
        self.assertFalse(api.active_annotators)
        self.assertEqual(self.stage.Flatten().ExportToString(), before)

    def test_second_camera_instance_uses_same_class_without_hardware_name_branches(self):
        second = copy.deepcopy(self.raw["sensors"]["front_d435"])
        second["model"] = "Another camera"
        second["mount_link"] = "rear_camera_mount"
        for role, output in second["outputs"].items():
            output.update(name="rear_" + role, prim_name="rear_" + role,
                          ros_topic="/rear/" + role, camera_info_topic="/rear/" + role + "/info")
        self.raw["sensors"]["rear_camera"] = second
        UsdGeom.Xform.Define(self.stage, "/World/G1_Robot/rear_camera_mount")
        manager = self.manager().start(attach_readers=False)
        self.assertEqual(type(manager.devices[0]), type(manager.devices[-1]))
        self.assertIn("rear_rgb", manager.paths)
        self.assertTrue(self.stage.GetPrimAtPath(manager.paths["rear_depth"]).IsA(UsdGeom.Camera))

    def test_duplicate_names_or_paths_are_rejected_before_creation(self):
        for duplicate_path in (False, True):
            with self.subTest(duplicate_path=duplicate_path):
                second = copy.deepcopy(self.raw["sensors"]["front_d435"])
                if duplicate_path:
                    for role, output in second["outputs"].items():
                        output["name"] = "second_" + role
                else:
                    for role, output in second["outputs"].items():
                        output["prim_name"] = "second_" + role
                self.raw["sensors"]["second"] = second
                before = self.stage.Flatten().ExportToString()
                with self.assertRaisesRegex(ValueError, "Duplicate"):
                    self.manager().start(attach_readers=False)
                self.assertEqual(self.stage.Flatten().ExportToString(), before)


if __name__ == "__main__":
    unittest.main()
