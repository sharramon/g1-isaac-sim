"""Publish the G1 perception sensors through Isaac Sim's native ROS 2 bridge."""

import json
import os
from pathlib import Path

from pxr import Gf, Sdf, UsdGeom

from Sensors import g1_sensors
from ROS2.ros2_environment import require_prepared_process


GRAPH_PATH = "/G1SensorROS2"
OWNER_KEY = "g1Ros2Setup"
QOS_SENSOR = json.dumps({
    "history": "keepLast", "depth": 5, "reliability": "bestEffort",
    "durability": "volatile", "deadline": 0.0, "lifespan": 0.0,
    "liveliness": "systemDefault", "leaseDuration": 0.0,
})
_runtime = None


def _optical_frames(stage, paths):
    frames = {}
    for name, sensor_path in paths.items():
        if not stage.GetPrimAtPath(sensor_path).IsA(UsdGeom.Camera):
            frames[name] = ("g1_" + name, sensor_path)
            continue
        frame_id = "g1_" + name + "_optical"
        path = sensor_path + "/" + frame_id
        existing = stage.GetPrimAtPath(path)
        if existing and not existing.GetCustomDataByKey(OWNER_KEY):
            raise RuntimeError(f"An unrelated prim occupies {path}")
        frame = UsdGeom.Xform.Define(stage, path)
        frame.GetPrim().SetCustomDataByKey(OWNER_KEY, True)
        # USD camera -Z/+Y becomes ROS optical +Z/-Y.
        frame.ClearXformOpOrder()
        frame.AddOrientOp().Set(Gf.Quatf(0, 1, 0, 0))
        frames[name] = (frame_id, path)
    return frames


def graph_spec(products, frames, domain_id, settings):
    """Build a native OmniGraph specification, also checked without starting Kit."""
    bridge = "isaacsim.ros2.bridge."
    nodes = [
        ("Tick", "omni.graph.action.OnPlaybackTick"),
        ("Context", bridge + "ROS2Context"),
        ("Time", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("Clock", bridge + "ROS2PublishClock"),
        ("TF", bridge + "ROS2PublishTransformTree"),
    ]
    connections = [
        ("Tick.outputs:tick", "Clock.inputs:execIn"),
        ("Tick.outputs:tick", "TF.inputs:execIn"),
        ("Time.outputs:simulationTime", "Clock.inputs:timeStamp"),
        ("Time.outputs:simulationTime", "TF.inputs:timeStamp"),
        ("Context.outputs:context", "Clock.inputs:context"),
        ("Context.outputs:context", "TF.inputs:context"),
    ]
    values = [
        ("Context.inputs:domain_id", domain_id),
        ("Context.inputs:useDomainIDEnvVar", False),
        ("Time.inputs:resetOnStop", True),
        ("Clock.inputs:topicName", "/clock"),
        ("TF.inputs:topicName", "/tf"),
        ("TF.inputs:parentPrim", [Sdf.Path("/World")]),
        ("TF.inputs:targetPrims", [Sdf.Path(path) for _, path in frames.values()]),
    ]
    outputs = []
    used_topics = set()
    for index, sensor in enumerate(products):
        spec = settings[sensor]
        if spec.ros_topic is None:
            continue
        for topic in (spec.ros_topic, spec.camera_info_topic):
            if topic is not None:
                if topic in used_topics:
                    raise ValueError(f"Duplicate sensor ROS topic: {topic}")
                used_topics.add(topic)
        node = f"Sensor{index}_{sensor}"
        if spec.kind == "lidar":
            outputs.append((node, sensor, "ROS2RtxLidarHelper", spec.ros_topic, "point_cloud"))
        else:
            outputs.append((node, sensor, "ROS2CameraHelper", spec.ros_topic, spec.kind))
            if spec.camera_info_topic is not None:
                outputs.append((node + "Info", sensor, "ROS2CameraInfoHelper", spec.camera_info_topic, None))
    for node, sensor, helper, topic, data_type in outputs:
        nodes.append((node, bridge + helper))
        connections.extend([
            ("Tick.outputs:tick", node + ".inputs:execIn"),
            ("Context.outputs:context", node + ".inputs:context"),
        ])
        values.extend([
            (node + ".inputs:renderProductPath", products[sensor]),
            (node + ".inputs:frameId", frames[sensor][0]),
            (node + ".inputs:topicName", topic),
            (node + ".inputs:nodeNamespace", ""),
            (node + ".inputs:qosProfile", QOS_SENSOR),
            (node + ".inputs:queueSize", 5),
            (node + ".inputs:useSystemTime", False),
            (node + ".inputs:resetSimulationTimeOnStop", True),
        ])
        if data_type:
            values.append((node + ".inputs:type", data_type))
        if settings[sensor].kind == "lidar":
            # Partial scan per rendered frame avoids accumulating points over
            # a moving robot pose; RViz applies the sensor's current TF.
            values.append((node + ".inputs:fullScan", False))
    return nodes, connections, values


def start(robot_path=None, domain_id=0, config_path=g1_sensors.SENSOR_CONFIG_PATH):
    """Run inside the GUI. Retain walking and the current robot placement."""
    global _runtime
    import carb
    import omni.graph.core as og
    import omni.kit.app
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension

    if isinstance(domain_id, bool) or not isinstance(domain_id, int) or not 0 <= domain_id <= 232:
        raise ValueError("ROS domain_id must be an integer between 0 and 232")
    # Check before enabling the bridge: a failed extension startup can stop the
    # timeline during its shutdown. Changing LD_LIBRARY_PATH now is too late.
    require_prepared_process()
    stage = omni.usd.get_context().get_stage()
    if stage is None or not stage.GetPrimAtPath("/World"):
        raise RuntimeError("Open the custom scene with its /World prim first")
    config = g1_sensors.load_sensor_config(config_path)
    robot_path = config.robot_path if robot_path is None else robot_path
    stop()
    existing = stage.GetPrimAtPath(GRAPH_PATH)
    if existing:
        if not existing.GetCustomDataByKey(OWNER_KEY):
            raise RuntimeError(f"An unrelated graph occupies {GRAPH_PATH}")
        stage.RemovePrim(GRAPH_PATH)

    # Set before loading Fast DDS. UDP avoids shared-memory discovery failures
    # between separate containers on the same host network.
    profile = Path(__file__).resolve().parents[2] / "config/fastdds_udp.xml"
    os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", str(profile))
    enable_extension("isaacsim.ros2.bridge")
    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled("isaacsim.ros2.bridge"):
        raise RuntimeError("Isaac Sim's ROS 2 bridge failed to load; check the GUI log")
    from isaacsim.ros2.bridge import _ros2_bridge
    if not _ros2_bridge.acquire_ros2_bridge_interface().get_startup_status():
        raise RuntimeError("ROS 2 bridge startup failed; check its internal Humble library setup")

    streams = g1_sensors._runtime
    if streams is None or not streams.running or streams.stage != stage or streams.config != config or not all(
        path.startswith(robot_path + "/") for path in streams.paths.values()
    ):
        streams = g1_sensors.start(robot_path, config_path=config_path)
    frames = _optical_frames(stage, streams.paths)
    products = {name: product.path for name, product in streams.products.items()}
    nodes, connections, values = graph_spec(products, frames, domain_id, streams.settings)
    try:
        og.Controller.edit({"graph_path": GRAPH_PATH, "evaluator_name": "execution"}, {
            og.Controller.Keys.CREATE_NODES: nodes,
            og.Controller.Keys.CONNECT: connections,
            og.Controller.Keys.SET_VALUES: values,
        })
        stage.GetPrimAtPath(GRAPH_PATH).SetCustomDataByKey(OWNER_KEY, True)
    except Exception:
        if stage.GetPrimAtPath(GRAPH_PATH):
            stage.RemovePrim(GRAPH_PATH)
        raise

    _runtime = {"stage": stage, "streams": streams, "domain_id": domain_id}
    carb.log_warn(f"G1 ROS2: publishing on ROS domain {domain_id}; RViz fixed frame = World")
    carb.log_warn("G1 ROS2: enabled device images/CameraInfo, lidar XYZ, /tf and /clock; press Play for data")
    return _runtime


def stop():
    """Stop this ROS graph; leave physics, walking and local sensor readers active."""
    global _runtime
    import omni.usd

    runtime, _runtime = _runtime, None
    if runtime is None:
        return
    stage = omni.usd.get_context().get_stage()
    if stage == runtime["stage"]:
        prim = stage.GetPrimAtPath(GRAPH_PATH)
        if prim and prim.GetCustomDataByKey(OWNER_KEY):
            stage.RemovePrim(GRAPH_PATH)
