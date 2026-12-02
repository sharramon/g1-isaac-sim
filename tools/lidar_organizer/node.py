import signal
import sys
from pathlib import Path

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parent))
from organizer import LidarGridOrganizer, TurnCollector, load_settings, matrix_from_pose, transform_points  # noqa: E402

DEFAULT_CONFIG = Path(__file__).resolve().parents[2] / "config" / "lidar_organizer.json"


def points_from_cloud(msg):
    return point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z")).astype(np.float32, copy=False)


def cloud_from_grid(grid, header):
    height, width = grid.shape[:2]
    msg = PointCloud2()
    msg.header = header
    msg.height, msg.width = height, width
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * width
    msg.is_dense = False  # empty cells are NaN
    msg.data = np.ascontiguousarray(grid, dtype=np.float32).tobytes()
    return msg


def seconds(stamp):
    return Time.from_msg(stamp).nanoseconds * 1e-9


class LidarOrganizerNode(Node):
    def __init__(self, settings):
        super().__init__("lidar_organizer", parameter_overrides=[Parameter("use_sim_time", value=settings["use_sim_time"])])
        lidar = settings["lidar"]
        self.organizer = LidarGridOrganizer.from_lidar(lidar)
        # nvblox treats every message as a full turn, so send one grid per turn, not per slice.
        self.turns = TurnCollector(1.0 / lidar["nominal_scan_hz"])
        self.fixed_frame = settings["fixed_frame"]
        self.tf_timeout = Duration(seconds=settings["tf_timeout_s"])
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self, spin_thread=True)
        # Isaac publishes best effort; nvblox subscribes reliable by default.
        self.publisher = self.create_publisher(PointCloud2, settings["output_topic"], settings["queue_depth"])
        self.create_subscription(PointCloud2, settings["input_topic"], self.on_points, qos_profile_sensor_data)
        args = " ".join(f"-p {k}:={str(v).lower()}" for k, v in self.organizer.nvblox_params().items())
        self.get_logger().info(f"{settings['input_topic']} -> {settings['output_topic']}, "
                               f"grid {self.organizer.height} x {self.organizer.width}, "
                               f"one grid per {self.turns.period_s * 1000:.0f} ms turn. nvblox: {args}")

    def on_points(self, msg):
        turn = self.turns.add(seconds(msg.header.stamp), msg)
        if turn is None:
            return
        newest = turn[-1][1]
        try:
            points = np.concatenate([self.in_frame_of(newest, m) for _, m in turn])
        except TransformException as error:
            self.get_logger().warn(f"Skipped a turn, no transform: {error}", throttle_duration_sec=5.0)
            return
        self.publisher.publish(cloud_from_grid(self.organizer.organize(points), newest.header))

    def in_frame_of(self, target, msg):
        # Deskew: move an older slice into the lidar frame at the newest slice's time.
        points = points_from_cloud(msg)
        if msg is target:
            return points
        t = self.tf.lookup_transform_full(
            target.header.frame_id, Time.from_msg(target.header.stamp),
            msg.header.frame_id, Time.from_msg(msg.header.stamp),
            self.fixed_frame, timeout=self.tf_timeout).transform
        matrix = matrix_from_pose((t.translation.x, t.translation.y, t.translation.z),
                                  (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
        return transform_points(points, matrix)


def stop(*_):
    raise KeyboardInterrupt


def main():
    # Handle Ctrl+C and kill ourselves, so ROS isn't shut down mid-publish.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    # First non-ROS argument is the config path.
    args = remove_ros_args(sys.argv)[1:]
    node = LidarOrganizerNode(load_settings(args[0] if args else DEFAULT_CONFIG))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
