from __future__ import annotations

import math
import time
from typing import Dict, Optional, Sequence, Tuple

from .protocol import FLAG_ARMED, PoseCommand

TOPIC = "/g1/neck/target"
STATE_TOPIC = "/g1/neck/state"     # JointState: actual yaw, pitch
MODE_TOPIC  = "/g1/neck/mode"      # String: track / hold / center
STATE_PERIOD_S = 0.05              # 20 Hz
JOINTS = {"yaw": "neck_yaw", "pitch": "neck_pitch"}

class NeckRos2:
    def __init__(self, watchdog, limits: Dict[str, Tuple[float, float]], link_timeout_s:float,
                 topic: str = TOPIC, clock=time.monotonic, state=None):
        self._watchdog = watchdog
        self._limits = {axis: tuple(limits[axis]) for axis in JOINTS}
        self._timeout = link_timeout_s
        self._topic = topic
        self._clock = clock
        self._seq = 0
        self._last: Optional[float] = None
        self._linked = False
        self._node = None
        self._update = None
        self._state = state
        self._state_last = None
        self._state_pub = None
        self._mode_pub = None

    def on_message(self, names: Sequence[str], positions: Sequence[float]) -> Optional[PoseCommand]:
        # Find yaw/pitch by name, clamp, send one armed pose. Bad message -> ignored (None).
        index = {name: i for i, name in enumerate(names)}
        try:
            angles = {axis: float(positions[index[joint]]) for axis, joint in JOINTS.items()}
        except (KeyError, IndexError, TypeError, ValueError):
            return None
        if not all(math.isfinite(value) for value in angles.values()):
            return None
        for axis, (low, high) in self._limits.items():
            angles[axis] = min(max(angles[axis], low), high)
        self._last = self._clock()
        if not self._linked:
            self._linked = True
            self._watchdog.on_link(True)
        self._seq += 1
        cmd = PoseCommand(seq=self._seq, flags=FLAG_ARMED, t_quest_ms=0.0,
                          yaw=angles["yaw"], pitch=angles["pitch"])
        self._watchdog.on_pose(cmd)
        return cmd

    def check_link(self) -> None:
        # Silence longer than the timeout -> link down, once
        if self._linked and self._clock() - self._last > self._timeout:
            self._linked = False
            self._watchdog.on_link(False)

    def state_due(self) -> bool:
        # tests can drive it with the fake clock
        if self._state is None:
            return False
        now = self._clock()
        if self._state_last is not None and now - self._state_last < STATE_PERIOD_S:
            return False
        self._state_last = now
        return True

    def start(self) -> None:
        # Bridge on, subscribe, then handle messages on every Kit update.
        import omni.kit.app
        from isaacsim.core.utils.extensions import enable_extension
        from ROS2.ros2_environment import require_prepared_process

        require_prepared_process()
        enable_extension("isaacsim.ros2.bridge")  # makes the bundled rclpy importable
        import rclpy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        if not rclpy.ok():
            rclpy.init()
        self._rclpy = rclpy
        self._node = rclpy.create_node("g1_sim_neck")
        self._node.create_subscription(
            JointState, self._topic, lambda msg: self.on_message(msg.name, msg.position), 10)
        if self._state is not None:
            self._state_pub = self._node.create_publisher(JointState, STATE_TOPIC, 10)
            self._mode_pub = self._node.create_publisher(String, MODE_TOPIC, 10)
            self._msgs = (JointState, String)
        self._update = (
            omni.kit.app.get_app().get_update_event_stream()
            .create_subscription_to_pop(self._on_update, name="neck_ros2")
        )

    def stop(self) -> None:
        # Stop handling, drop our node (not rclpy.shutdown: the context is shared), link down.
        self._update = None
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        self._linked = False
        self._watchdog.on_link(False)

    def _on_update(self, event) -> None:
        # Handle a waiting message without blocking, then check for silence; stop on an error.
        try:
            self._rclpy.spin_once(self._node, timeout_sec=0)
            self.check_link()
            if self.state_due():
                self._publish_state()
        except Exception as error:
            import carb

            self.stop()
            carb.log_error(f"Neck ROS 2 input stopped: {error}")

    def _publish_state(self) -> None:
        # Send the driver's real angles and mode
        JointState, String = self._msgs
        s = self._state()
        joints = JointState()
        joints.name = [JOINTS["yaw"], JOINTS["pitch"]]
        joints.position = [float(s["yaw"]), float(s["pitch"])]
        self._state_pub.publish(joints)
        mode = String()
        mode.data = s["mode"]
        self._mode_pub.publish(mode)