"""KISS-ICP (lidar only, no IMU) on a prepared bag's /points; writes TUM of the lidar pose.

    python3 run_kiss.py <prepared_bag> <out.tum> [--no-deskew]
"""

import argparse

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP

TS = get_typestore(Stores.ROS2_HUMBLE)


def quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag"); ap.add_argument("out")
    ap.add_argument("--no-deskew", action="store_true")
    a = ap.parse_args()
    cfg = KISSConfig()
    cfg.data.max_range = 40.0
    cfg.data.min_range = 0.3
    cfg.data.deskew = not a.no_deskew
    cfg.mapping.voxel_size = 0.4
    odom = KissICP(cfg)
    lines = []
    with Reader(a.bag) as r:
        for c, _, raw in r.messages():
            if c.topic != "/points":
                continue
            m = TS.deserialize_cdr(raw, c.msgtype)
            rec = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)
            xyz = rec[:, 0:12].copy().view(np.float32).reshape(-1, 3).astype(np.float64)
            t = rec[:, 16:20].copy().view(np.float32).ravel().astype(np.float64)
            span = t.max() - t.min()
            rel = (t - t.min()) / span if span > 0 else np.zeros_like(t)
            odom.register_frame(xyz, rel)
            T = odom.last_pose
            s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            lines.append("%.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f" % (s, *T[:3, 3], *quat(T[:3, :3])))
    open(a.out, "w").write("\n".join(lines) + "\n")
    print("poses", len(lines))


if __name__ == "__main__":
    main()
