"""Subscribe to an Odometry topic and write TUM lines (t x y z qx qy qz qw) until killed."""
import sys
import rclpy
from nav_msgs.msg import Odometry

out = open(sys.argv[2], "w", buffering=1)
rclpy.init()
node = rclpy.create_node("odom_to_tum")
def cb(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    out.write(f"{t:.6f} {p.x:.6f} {p.y:.6f} {p.z:.6f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {q.w:.6f}\n")
node.create_subscription(Odometry, sys.argv[1], cb, 100)
rclpy.spin(node)
