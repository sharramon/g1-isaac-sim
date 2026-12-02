import json
import signal
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from nvblox_msgs.msg import Mesh
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Empty, UInt8MultiArray
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tracker import BlockTracker, map_blocks  # noqa: E402

DEFAULT_CONFIG = Path(__file__).resolve().parents[2] / "config" / "mesh_packer.json"


class MeshPacker(Node):
    # nvblox mesh -> compact changed blocks at a fixed rate, for the Quest (see map_blocks.py).
    def __init__(self, cfg):
        super().__init__("mesh_packer")
        self.cfg = cfg
        self.tracker = BlockTracker(cfg["change_threshold_m"], cfg.get("keep_beyond_m"))
        self.tf = Buffer()
        self._tf_listener = TransformListener(self.tf, self)
        self.publisher = self.create_publisher(UInt8MultiArray, cfg["blocks_topic"], 100)
        self.create_subscription(Mesh, cfg["mesh_topic"], self.on_mesh, 10)
        self.create_subscription(Empty, cfg["resync_topic"], self.on_resync, 10)
        self.create_timer(1.0 / cfg["rate_hz"], self.flush)
        self.create_timer(cfg["stats_period_s"], self.stats)
        self.sent_bytes = self.sent_records = 0
        self.stats_t = time.monotonic()
        self.get_logger().info(f"{cfg['mesh_topic']} -> {cfg['blocks_topic']} at {cfg['rate_hz']} Hz, "
                               f"skip changes under {cfg['change_threshold_m'] * 100:.1f} cm")

    def on_mesh(self, msg):
        if msg.clear:
            self.tracker.clear()
        self.tracker.robot = self.robot_position()
        for idx, block in zip(msg.block_indices, msg.blocks):
            v = np.array([(p.x, p.y, p.z) for p in block.vertices], np.float32).reshape(-1, 3)
            self.tracker.update((idx.x, idx.y, idx.z), msg.block_size_m, v, np.asarray(block.triangles))

    def robot_position(self):
        # Newest robot position in the map frame; the last known one while /tf doesn't have it.
        try:
            t = self.tf.lookup_transform(self.cfg["map_frame"], self.cfg["robot_frame"], rclpy.time.Time())
        except Exception:  # noqa: BLE001 - not published yet
            return self.tracker.robot
        p = t.transform.translation
        return np.array([p.x, p.y, p.z])

    def on_resync(self, _msg):
        self.get_logger().info("resync requested: sending the whole map")
        self.tracker.resync()

    def flush(self):
        records = self.tracker.take_changes()
        for data in map_blocks.messages(records, self.cfg["max_message_bytes"]):
            out = UInt8MultiArray()
            out.data = data
            self.publisher.publish(out)
            self.sent_bytes += len(data)
        self.sent_records += len(records)

    def stats(self):
        now = time.monotonic()
        dt, self.stats_t = now - self.stats_t, now
        self.get_logger().info(f"map {len(self.tracker.latest)} blocks, {self.tracker.triangles()} triangles; "
                               f"sent {self.sent_records} records, {self.sent_bytes / dt / 1024:.0f} KiB/s")
        self.sent_bytes = self.sent_records = 0


def stop(*_):
    raise KeyboardInterrupt


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    args = remove_ros_args(sys.argv)[1:]
    cfg = json.loads(Path(args[0] if args else DEFAULT_CONFIG).read_text())
    node = MeshPacker(cfg)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
