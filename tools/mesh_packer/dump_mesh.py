import argparse
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from nvblox_msgs.msg import Mesh
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tracker import BlockTracker, map_blocks  # noqa: E402


def main():
    # Save the current nvblox mesh and robot pose as one map message file, for testing the Quest page offline.
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--map-frame", default="World")
    ap.add_argument("--robot-frame", default="g1_lidar")
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("dump_mesh", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
    tf = Buffer()
    TransformListener(tf, node)
    tracker = BlockTracker(0.0)

    def on_mesh(msg):
        if msg.clear:
            tracker.clear()
        for idx, block in zip(msg.block_indices, msg.blocks):
            v = np.array([(p.x, p.y, p.z) for p in block.vertices], np.float32).reshape(-1, 3)
            tracker.update((idx.x, idx.y, idx.z), msg.block_size_m, v, np.asarray(block.triangles))

    node.create_subscription(Mesh, "/nvblox_node/mesh", on_mesh, 10)
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    t = tf.lookup_transform(args.map_frame, args.robot_frame, rclpy.time.Time())
    tr, q = t.transform.translation, t.transform.rotation
    records = tracker.take_changes()
    records.append(map_blocks.pack_pose(t.header.stamp.sec + t.header.stamp.nanosec * 1e-9,
                                        (tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w)))
    data = b"".join(map_blocks.messages(records, 1 << 30))
    Path(args.out).write_bytes(data)
    print(f"wrote {args.out}: {len(tracker.latest)} blocks, {tracker.triangles()} triangles, "
          f"{len(data) / 1024:.0f} KiB, robot at ({tr.x:.2f}, {tr.y:.2f}, {tr.z:.2f})")


if __name__ == "__main__":
    main()
