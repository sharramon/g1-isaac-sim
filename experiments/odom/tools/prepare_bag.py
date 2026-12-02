"""Turn a recorded sim bag into what FAST-LIO2 / KISS-ICP need.

The sim publishes the lidar as ~66 Hz slices with x, y, z only. This gathers the
slices into 10 Hz scans and gives every point a per-point time (its slice's
stamp minus the scan's start), in Velodyne layout (x y z intensity time ring),
which FAST-LIO2 reads with lidar_type 2. The IMU and /clock are copied.
It also writes the true lidar pose from /tf (World -> g1_lidar) as TUM text.

    python3 prepare_bag.py <in_bag_dir> <out_bag_dir> [--scan-hz 10]
"""

import argparse
import struct
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader, Writer
from rosbags.typesys import Stores, get_typestore

TS = get_typestore(Stores.ROS2_HUMBLE)
PointCloud2 = TS.types["sensor_msgs/msg/PointCloud2"]
PointField = TS.types["sensor_msgs/msg/PointField"]
Header = TS.types["std_msgs/msg/Header"]
Time = TS.types["builtin_interfaces/msg/Time"]

FIELDS = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7), ("time", 16, 7), ("ring", 20, 4)]
POINT_STEP = 24
RNG = np.random.default_rng(0)
GYRO_BIAS = np.array([0.01, -0.01, 0.01])      # rad/s, constant, unknown to FAST-LIO2
ACC_BIAS = np.array([0.05, 0.05, -0.05])       # m/s^2   # 5 float32 + uint16 ring + 2 bytes padding


def stamp_s(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def xyz_of(msg):
    off = {f.name: f.offset for f in msg.fields}
    raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(-1, msg.point_step)
    cols = [raw[:, off[c]:off[c] + 4].copy().view(np.float32).ravel() for c in "xyz"]
    return np.stack(cols, axis=1)


def make_cloud(points, times, t0, frame):
    n = len(points)
    buf = np.zeros((n, POINT_STEP), np.uint8)
    buf[:, 0:12] = points.astype(np.float32).view(np.uint8).reshape(n, 12)
    buf[:, 12:16] = np.full(n, 100.0, np.float32).view(np.uint8).reshape(n, 4)  # sim has no intensity
    buf[:, 16:20] = times.astype(np.float32).view(np.uint8).reshape(n, 4)
    # ring stays 0: FAST-LIO2 uses the given per-point time instead of rings
    sec = int(t0); nsec = int(round((t0 - sec) * 1e9))
    return PointCloud2(
        header=Header(stamp=Time(sec=sec, nanosec=nsec), frame_id=frame), height=1, width=n,
        fields=[PointField(name=a, offset=b, datatype=c, count=1) for a, b, c in FIELDS],
        is_bigendian=False, point_step=POINT_STEP, row_step=POINT_STEP * n,
        data=buf.ravel(), is_dense=True)


def point_times(xyz, t_slice, mode, spin_hz):
    """Absolute time of each point in one slice (a CCW wedge of the 10 Hz spin)."""
    if mode == "off" or len(xyz) < 2:
        return np.full(len(xyz), t_slice)
    az = np.arctan2(xyz[:, 1], xyz[:, 0])
    s = np.sort(az)
    gaps = np.diff(np.r_[s, s[0] + 2 * np.pi])
    i = int(np.argmax(gaps))
    lo, hi = s[(i + 1) % len(s)], s[i]          # wedge runs CCW from lo to hi
    rate = 2 * np.pi * spin_hz
    if mode == "end":                           # stamp = time of the last point (at hi)
        return t_slice - np.mod(hi - az, 2 * np.pi) / rate
    return t_slice + np.mod(az - lo, 2 * np.pi) / rate   # stamp = time of the first point (at lo)


def quat_to_tum(tr):
    t, q = tr.translation, tr.rotation
    return t.x, t.y, t.z, q.x, q.y, q.z, q.w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inp"); ap.add_argument("out")
    ap.add_argument("--scan-hz", type=float, default=10.0)
    ap.add_argument("--azimuth-time", choices=("off", "end", "start"), default="off",
                    help="per-point time from azimuth (lidar spins CCW at --spin-hz); the slice "
                         "stamp marks the end or the start of its wedge. off = slice stamp for all")
    ap.add_argument("--spin-hz", type=float, default=10.0)
    ap.add_argument("--skip", type=float, default=0.0,
                    help="drop the first N seconds of sim time (start odometry later, e.g. after a hang settles)")
    ap.add_argument("--noise", action="store_true",
                    help="add sensor noise: lidar range 2 cm; gyro 0.005 rad/s + bias 0.01 rad/s; "
                         "accel 0.05 m/s^2 + bias 0.05 m/s^2 (pessimistic for a MID-360 IMU)")
    a = ap.parse_args()
    period = 1.0 / a.scan_hz
    out_dir = Path(a.out)
    gt_lines, n_scans, n_imu, slice_counts = [], 0, 0, []
    with Reader(a.inp) as r, Writer(out_dir, version=8) as w:
        conns = {c.topic: c for c in r.connections}
        c_pts = w.add_connection("/points", PointCloud2.__msgtype__, typestore=TS)
        c_imu = w.add_connection("/imu", "sensor_msgs/msg/Imu", typestore=TS) if "/g1/imu" in conns else None
        c_clk = w.add_connection("/clock", "rosgraph_msgs/msg/Clock", typestore=TS) if "/clock" in conns else None
        acc, acc_t, scan_t0, frame = [], [], None, "g1_lidar"
        t_start = None
        for conn, ts, raw in r.messages():
            if a.skip > 0 and conn.topic in ("/g1/lidar/points", "/g1/imu", "/clock", "/tf"):
                m0 = TS.deserialize_cdr(raw, conn.msgtype)
                t_msg = (m0.clock.sec + m0.clock.nanosec * 1e-9 if conn.topic == "/clock" else
                         stamp_s(m0.transforms[0].header) if conn.topic == "/tf" else stamp_s(m0.header))
                if t_start is None and conn.topic in ("/g1/imu", "/g1/lidar/points"):
                    t_start = t_msg
                if t_start is None or t_msg < t_start + a.skip:
                    continue
            if conn.topic == "/g1/lidar/points":
                msg = TS.deserialize_cdr(raw, conn.msgtype)
                t = stamp_s(msg.header)
                frame = msg.header.frame_id
                if scan_t0 is None:
                    scan_t0 = t
                if t - scan_t0 >= period and acc:
                    pts = np.concatenate(acc); tabs = np.concatenate(acc_t)
                    t_first = float(tabs.min())
                    cloud = make_cloud(pts, (tabs - t_first).astype(np.float32), t_first, frame)
                    w.write(c_pts, int(t_first * 1e9), TS.serialize_cdr(cloud, cloud.__msgtype__))
                    n_scans += 1; slice_counts.append(len(acc))
                    acc, acc_t, scan_t0 = [], [], t
                xyz = xyz_of(msg)
                xyz = xyz[np.isfinite(xyz).all(axis=1)]
                if a.noise:
                    rng_ = np.linalg.norm(xyz, axis=1, keepdims=True)
                    xyz = xyz * (1 + RNG.normal(0, 0.02, rng_.shape) / np.maximum(rng_, 1e-3))
                acc.append(xyz); acc_t.append(point_times(xyz, t, a.azimuth_time, a.spin_hz))
            elif conn.topic == "/g1/imu" and c_imu is not None:
                msg = TS.deserialize_cdr(raw, conn.msgtype)
                if a.noise:
                    g = RNG.normal(0, 0.005, 3) + GYRO_BIAS
                    f = RNG.normal(0, 0.05, 3) + ACC_BIAS
                    msg.angular_velocity.x += g[0]; msg.angular_velocity.y += g[1]; msg.angular_velocity.z += g[2]
                    msg.linear_acceleration.x += f[0]; msg.linear_acceleration.y += f[1]; msg.linear_acceleration.z += f[2]
                    raw = TS.serialize_cdr(msg, conn.msgtype)
                w.write(c_imu, int(stamp_s(msg.header) * 1e9), raw)
                n_imu += 1
            elif conn.topic == "/clock" and c_clk is not None:
                clk = TS.deserialize_cdr(raw, conn.msgtype).clock   # bag time = sim time, like the rest
                w.write(c_clk, clk.sec * 1000000000 + clk.nanosec, raw)
            elif conn.topic == "/tf":
                msg = TS.deserialize_cdr(raw, conn.msgtype)
                for tr in msg.transforms:
                    if tr.child_frame_id == frame or tr.child_frame_id == "g1_lidar":
                        gt_lines.append("%.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f" % (stamp_s(tr.header), *quat_to_tum(tr.transform)))
    (out_dir.parent / (out_dir.name + "_gt.tum")).write_text("\n".join(gt_lines) + "\n")
    print(f"scans {n_scans} (slices/scan median {np.median(slice_counts) if slice_counts else 0}), imu {n_imu}, gt poses {len(gt_lines)}")


if __name__ == "__main__":
    main()
