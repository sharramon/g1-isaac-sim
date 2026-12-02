"""Offline checks for tools/sim_neck_agent (no ROS graph, no PC, no Isaac).

Run inside the agent image (needs aiortc, av, numpy):
    docker compose -f compose_sim_neck_agent.yaml run --rm sim_neck_agent \
        python3 /workspace/Isaac_test/tests/check_sim_neck_agent.py
"""

import math
import struct
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "sim_neck_agent"))
import sim_neck_agent as agent  # noqa: E402


def packet(yaw, pitch, armed=True, seq=1):
    return struct.pack(agent.POSE_FMT, seq, 1 if armed else 0, 0.0, yaw, pitch)


class PoseCheck(unittest.TestCase):
    def test_armed_packet_becomes_a_target(self):
        yaw, pitch = agent.decode_pose(packet(0.5, 0.2), armed=True)
        self.assertAlmostEqual(yaw, 0.5, places=6)
        self.assertAlmostEqual(pitch, 0.2, places=6)

    def test_nothing_is_published_unless_pc_and_packet_are_both_armed(self):
        self.assertIsNone(agent.decode_pose(packet(0.5, 0.2), armed=False))
        self.assertIsNone(agent.decode_pose(packet(0.5, 0.2, armed=False), armed=True))

    def test_malformed_packets_are_bad(self):
        self.assertEqual(agent.decode_pose(b"\x00" * 10, armed=True), "bad")
        self.assertEqual(agent.decode_pose(packet(float("nan"), 0.0), armed=True), "bad")
        self.assertEqual(agent.decode_pose("text", armed=True), "bad")


class VideoCheck(unittest.TestCase):
    def test_left_eye_is_on_the_left(self):
        left = np.full((agent.EYE_H, agent.EYE_W, 3), 10, np.uint8)
        right = np.full((agent.EYE_H, agent.EYE_W, 3), 200, np.uint8)
        frame = agent.side_by_side(left, right)
        self.assertEqual(frame.shape, (agent.EYE_H, 2 * agent.EYE_W, 3))
        self.assertEqual(frame[0, 0, 0], 10)
        self.assertEqual(frame[0, -1, 0], 200)

    def test_missing_or_wrong_size_eye_is_black(self):
        frame = agent.side_by_side(None, np.ones((10, 10, 3), np.uint8))
        self.assertEqual(frame.shape, (agent.EYE_H, 2 * agent.EYE_W, 3))
        self.assertEqual(int(frame.max()), 0)

    def test_fov_from_the_sim_zed_camera_info(self):
        k = [272.08742458, 0, 336, 0, 272.08742458, 188, 0, 0, 1]
        h, v = agent.fov_from_k(k, 672, 376)
        self.assertAlmostEqual(h, 102.0, delta=0.5)
        self.assertAlmostEqual(v, math.degrees(2 * math.atan(188 / 272.08742458)), delta=0.01)


class StateCheck(unittest.TestCase):
    def test_neck_state_reports_the_sim_angles_and_mode(self):
        msg = agent.neck_state_msg((0.21, -0.05), "track", pose_rx=7, pose_bad=1, now_ms=1.0)
        self.assertEqual(msg["t"], "neck_state")
        self.assertEqual(msg["mode"], "track")
        self.assertEqual((msg["yaw"], msg["pitch"]), (0.21, -0.05))
        self.assertEqual((msg["pose_rx"], msg["pose_bad"]), (7, 1))


if __name__ == "__main__":
    unittest.main()
