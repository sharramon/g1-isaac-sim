"""Check real G1 sensor delivery; run in a sourced ROS 2 environment."""

import argparse
import json
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=10)
    parser.add_argument("--zed", action="store_true", help="Also require enabled ZED left/right streams")
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error("--seconds must be positive")
    rclpy.init()
    node = rclpy.create_node("g1_sensor_delivery_check")
    topics = {
        "/g1/d435/color/image_raw": Image,
        "/g1/d435/depth/image_rect_raw": Image,
        "/g1/d435/color/camera_info": CameraInfo,
        "/g1/d435/depth/camera_info": CameraInfo,
        "/g1/lidar/points": PointCloud2,
        "/clock": Clock,
        "/tf": TFMessage,
    }
    if args.zed:
        for eye in ("left", "right"):
            topics[f"/g1/zed/{eye}/image_raw"] = Image
            topics[f"/g1/zed/{eye}/camera_info"] = CameraInfo
    counts = {topic: 0 for topic in topics}
    details = {}
    frames = set()

    def receive(topic, msg):
        counts[topic] += 1
        if isinstance(msg, Image):
            details[topic] = {
                "width": msg.width, "height": msg.height,
                "encoding": msg.encoding, "bytes": len(msg.data),
                "frame_id": msg.header.frame_id,
            }
        elif isinstance(msg, PointCloud2):
            details[topic] = {
                "points": msg.width * msg.height, "bytes": len(msg.data),
                "frame_id": msg.header.frame_id,
            }
        elif isinstance(msg, CameraInfo):
            details[topic] = {"width": msg.width, "height": msg.height, "fx": msg.k[0], "fy": msg.k[4]}
        elif isinstance(msg, TFMessage):
            frames.update((tf.header.frame_id, tf.child_frame_id) for tf in msg.transforms)

    subscriptions = [node.create_subscription(
        kind, topic, lambda msg, topic=topic: receive(topic, msg), qos_profile_sensor_data
    ) for topic, kind in topics.items()]
    started = time.monotonic()
    try:
        while time.monotonic() - started < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
        missing = [topic for topic, count in counts.items() if count == 0]
        empty = [topic for topic, info in details.items() if info.get("bytes", 1) == 0]
        empty += [topic for topic, info in details.items() if info.get("fx", 1) <= 0 or info.get("fy", 1) <= 0]
        expected_frames = {"g1_d435_rgb_optical", "g1_d435_depth_optical", "g1_lidar"}
        if args.zed:
            expected_frames.update({"g1_zed_left_optical", "g1_zed_right_optical"})
        available_frames = {child for parent, child in frames if parent == "World"}
        missing_frames = sorted(expected_frames - available_frames)
        passed = not (missing or empty or missing_frames)
        print(json.dumps({
            "passed": passed, "elapsed_wall_seconds": round(time.monotonic() - started, 2),
            "message_counts": counts, "latest": details,
            "tf_edges": sorted(frames), "missing_topics": missing,
            "empty_messages": empty, "missing_world_transforms": missing_frames,
            "publisher_counts": {topic: node.count_publishers(topic) for topic in topics},
            "discovered_topics": node.get_topic_names_and_types(),
        }, indent=2))
        return 0 if passed else 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
