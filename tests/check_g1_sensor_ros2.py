"""Validate optical frames and graph wiring using real USD, without launching Kit."""

import sys
import json
import re
import os
import unittest
from pathlib import Path
from unittest.mock import patch

extscache = Path(sys.prefix) / "lib/python3.11/site-packages/isaacsim/extscache"
sys.path.insert(0, str(next(extscache.glob("omni.usd.libs-*"))))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Scripts"))

from pxr import Gf, Plug, Usd, UsdGeom
from Sensors import g1_ros2, g1_sensors
from Sensors.sensor_config import parse_sensor_config
from ROS2.ros2_environment import launch_environment, require_prepared_process

Plug.Registry().RegisterPlugins(str(next(extscache.glob("omni.usd.schema.omni_sensors-*")) / "usd_plugins"))


class SensorROS2Check(unittest.TestCase):
    def setUp(self):
        self.config = json.loads(g1_sensors.SENSOR_CONFIG_PATH.read_text())

        self.config["sensors"]["swivel_zed"]["enabled"] = False  # tests start with the ZED off; ZED tests turn it on
    def test_launch_environment_is_idempotent_and_preserves_existing_paths(self):
        env = launch_environment({"LD_LIBRARY_PATH": "/example/nvidia", "DISPLAY": ":0"})
        self.assertEqual(env, launch_environment(env))
        self.assertEqual(env["ROS_DISTRO"], "humble")
        self.assertEqual(env["RMW_IMPLEMENTATION"], "rmw_fastrtps_cpp")
        self.assertTrue(env["LD_LIBRARY_PATH"].endswith(":/example/nvidia"))
        self.assertEqual(env["DISPLAY"], ":0")
        with patch.dict(os.environ, env, clear=True):
            require_prepared_process()

    def test_old_gui_is_rejected_before_bridge_startup(self):
        with patch.dict(os.environ, {}, clear=True):
            with self.assertRaisesRegex(RuntimeError, "Save the scene"):
                require_prepared_process()

    def test_ros_optical_axes_and_existing_robot_transform(self):
        for units in (0.01, 1.0):
            stage = Usd.Stage.CreateInMemory()
            UsdGeom.SetStageMetersPerUnit(stage, units)
            UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
            root = UsdGeom.Xform.Define(stage, "/World/G1_Robot")
            root.AddTranslateOp().Set(Gf.Vec3d(100, 20, 30))
            root.AddScaleOp().Set(Gf.Vec3f(1 / units))
            for link in ("d435_link", "mid360_link"):
                UsdGeom.Xform.Define(stage, "/World/G1_Robot/" + link)
            before = root.GetLocalTransformation()
            paths = g1_sensors.configure(stage, parse_sensor_config(self.config))
            frames = g1_ros2._optical_frames(stage, paths)
            cache = UsdGeom.XformCache()
            optical = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(frames["d435_rgb"][1]))
            # ROS optical Z forward follows robot X; optical Y down follows -Z.
            self.assertLess((optical.TransformDir(Gf.Vec3d(0, 0, 1)) - Gf.Vec3d(1, 0, 0)).GetLength(), 1e-5)
            self.assertLess((optical.TransformDir(Gf.Vec3d(0, 1, 0)) - Gf.Vec3d(0, 0, -1)).GetLength(), 1e-5)
            self.assertEqual(before, root.GetLocalTransformation())

    def publisher_inputs(self, zed=False):
        if zed:
            camera = self.config["sensors"]["swivel_zed"]
            camera.update(enabled=True, mount_link="zed_swivel", active_mode="1280x720_60fps",
                          local_pose={"translation_m": [0, 0, 0], "rotation_wxyz": [1, 0, 0, 0]})
        settings = g1_sensors.stream_settings(parse_sensor_config(self.config))
        frames = {name: ("g1_" + name + "_optical", "/World/" + name) for name in settings}
        frames["lidar"] = ("g1_lidar", "/World/lidar")
        products = {name: "/Render/" + name for name in settings}
        return products, frames, settings

    def test_publisher_frame_ids_match_tf_and_sim_clock(self):
        products, frames, settings = self.publisher_inputs(zed=True)
        nodes, links, values = g1_ros2.graph_spec(products, frames, 0, settings)
        values = dict(values)
        node_names = {name for name, kind in nodes}
        for source, target in links:
            self.assertIn(source.split(".")[0], node_names)
            self.assertIn(target.split(".")[0], node_names)
        topics = {}
        for node, node_type in nodes:
            if node + ".inputs:renderProductPath" not in values:
                continue
            sensor = next(name for name in products if products[name] == values[node + ".inputs:renderProductPath"])
            self.assertEqual(values[node + ".inputs:frameId"], frames[sensor][0])
            self.assertFalse(values[node + ".inputs:useSystemTime"])
            self.assertTrue(values[node + ".inputs:resetSimulationTimeOnStop"])
            self.assertIn(("Context.outputs:context", node + ".inputs:context"), links)
            topic = values[node + ".inputs:topicName"]
            self.assertNotIn(topic, topics)
            topics[topic] = node
        self.assertEqual(set(topics), {
            "/g1/d435/color/image_raw", "/g1/d435/color/camera_info",
            "/g1/d435/depth/image_rect_raw", "/g1/d435/depth/camera_info",
            "/g1/zed/left/image_raw", "/g1/zed/left/camera_info",
            "/g1/zed/right/image_raw", "/g1/zed/right/camera_info",
            "/g1/lidar/points",
        })
        self.assertEqual(values["Context.inputs:domain_id"], 0)
        self.assertFalse(values["Context.inputs:useDomainIDEnvVar"])
        self.assertTrue(values["Time.inputs:resetOnStop"])
        self.assertEqual([value for key, value in values.items() if key.endswith(".inputs:fullScan")], [False])

    def test_disabled_zed_has_no_publishers(self):
        products, frames, settings = self.publisher_inputs()
        nodes, links, values = g1_ros2.graph_spec(products, frames, 0, settings)
        topics = [value for name, value in values if name.endswith(".inputs:topicName")]
        self.assertFalse(any("/zed/" in topic for topic in topics))

    def test_custom_output_names_and_topics_need_no_model_specific_registry(self):
        device = self.config["sensors"]["front_d435"]
        device["outputs"]["rgb"].update(name="rear_rgb", ros_topic="/rear/image", camera_info_topic="/rear/info")
        products, frames, settings = self.publisher_inputs()
        nodes, _, values = g1_ros2.graph_spec(products, frames, 0, settings)
        topics = {value for field, value in values if field.endswith(".inputs:topicName")}
        self.assertIn("/rear/image", topics)
        self.assertIn("/rear/info", topics)
        self.assertNotIn("/g1/d435/color/image_raw", topics)
        names = [name for name, _ in nodes]
        self.assertEqual(len(names), len(set(names)))

    def test_duplicate_publisher_topics_are_rejected(self):
        self.config["sensors"]["front_d435"]["outputs"]["depth"]["ros_topic"] = "/g1/d435/color/image_raw"
        products, frames, settings = self.publisher_inputs()
        with self.assertRaisesRegex(ValueError, "Duplicate sensor ROS topic"):
            g1_ros2.graph_spec(products, frames, 0, settings)

    def test_graph_inputs_exist_in_installed_isaac_sim_schemas(self):
        products, frames, settings = self.publisher_inputs(zed=True)
        nodes, links, values = g1_ros2.graph_spec(products, frames, 0, settings)
        types = dict(nodes)
        docs = Path(sys.prefix) / "lib/python3.11/site-packages/isaacsim/exts"
        for attribute, value in values:
            node, field = attribute.split(".")
            extension, kind = types[node].rsplit(".", 1)
            text = (docs / extension / "ogn/docs" / ("Ogn" + kind + ".rst")).read_text()
            fields = set(re.findall(r"\*(inputs:[^*]+)\*", text))
            self.assertIn(field, fields, f"Unknown {types[node]} input {field}")


if __name__ == "__main__":
    unittest.main()
