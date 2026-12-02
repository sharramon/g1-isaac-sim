"""Pose gate rules. Run: cd tools/neck_hub && python3 -m unittest discover tests"""

import math
import pathlib
import struct
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from neck_server.pose_gate import (PoseGate, QUEST_FMT, ROBOT_FMT,  # noqa: E402
                                   quat_to_yaw_pitch)

CFG = {"max_rate_deg_s": 360, "ramp_rate_deg_s": 45, "ramp_done_deg": 2,
       "recenter_valid_s": 30, "manual_rate_hz": 50}
LIMITS = {"yaw": [-1.0, 1.2], "pitch": [-0.3, 0.9]}


def quat(yaw=0.0, pitch=0.0, roll=0.0):
    """Head turned yaw (left +) about +Y, then pitch (up +) about its own +X,
    then roll about its own -Z... as a WebXR quaternion (x, y, z, w)."""
    def mul(a, b):
        ax, ay, az, aw = a
        bx, by, bz, bw = b
        return (aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
                aw * bw - ax * bx - ay * by - az * bz)
    qy = (0, math.sin(yaw / 2), 0, math.cos(yaw / 2))
    qx = (math.sin(pitch / 2), 0, 0, math.cos(pitch / 2))
    qz = (0, 0, math.sin(roll / 2), math.cos(roll / 2))
    return mul(mul(qy, qx), qz)


def packet(seq, q, flags=0, t=1000.0):
    return struct.pack(QUEST_FMT, seq, flags, t, *q)


def unpack(pkt):
    return struct.unpack(ROBOT_FMT, pkt)


class QuatMath(unittest.TestCase):
    def test_identity_is_straight_ahead(self):
        self.assertEqual(quat_to_yaw_pitch(0, 0, 0, 1), (0.0, 0.0))

    def test_signs(self):
        yaw, pitch = quat_to_yaw_pitch(*quat(yaw=0.5))
        self.assertAlmostEqual(yaw, 0.5, 5)        # left is positive
        self.assertAlmostEqual(pitch, 0.0, 5)
        yaw, pitch = quat_to_yaw_pitch(*quat(pitch=0.4))
        self.assertAlmostEqual(pitch, 0.4, 5)      # up is positive
        self.assertAlmostEqual(yaw, 0.0, 5)

    def test_combined_and_roll_dropped(self):
        yaw, pitch = quat_to_yaw_pitch(*quat(yaw=-0.7, pitch=0.3, roll=0.9))
        self.assertAlmostEqual(yaw, -0.7, 5)
        self.assertAlmostEqual(pitch, 0.3, 5)

    def test_unnormalised_and_bad(self):
        q = [2 * v for v in quat(yaw=0.2)]
        self.assertAlmostEqual(quat_to_yaw_pitch(*q)[0], 0.2, 5)
        self.assertIsNone(quat_to_yaw_pitch(0, 0, 0, 0))
        self.assertIsNone(quat_to_yaw_pitch(float("nan"), 0, 0, 1))


class Gate(unittest.TestCase):
    def setUp(self):
        self.g = PoseGate(CFG, pose_stale_ms=100)
        self.g.set_limits(LIMITS)

    def feed(self, t, **kw):
        return self.g.on_quest_packet(packet(1, quat(**kw)), t)[0]

    def test_nothing_while_disarmed(self):
        self.assertIsNone(self.feed(0.0, yaw=0.3))
        self.assertIsNone(self.g.manual_tick(0.0, 0.0))

    def test_no_limits_no_output(self):
        self.g.limits = None
        self.g.arm(0.0, 0.0, 0.0)
        self.assertIsNone(self.feed(0.01, yaw=0.3))

    def test_bad_limits_rejected(self):
        self.assertFalse(self.g.set_limits({"yaw": [1, -1], "pitch": [0, 1]}))
        self.assertFalse(self.g.set_limits(None))
        self.assertIsNone(self.g.limits)

    def test_arm_ramps_from_robot_angle(self):
        self.feed(0.0, yaw=0.0)
        self.g.arm(0.0, 0.8, 0.5)                  # neck currently at (0.8, 0.5)
        _, flags, _, yaw, pitch = unpack(self.feed(0.02, yaw=0.0))
        self.assertEqual(flags & 1, 1)
        step = math.radians(45) * 0.02
        self.assertAlmostEqual(yaw, 0.8 - step, 4)  # moved one slow step, no snap
        self.assertAlmostEqual(pitch, 0.5 - step, 4)
        self.assertTrue(self.g.ramping)

    def test_head_movement_passes_through_the_ramp(self):
        self.feed(0.0, yaw=0.0)
        self.g.arm(0.0, 0.8, 0.0)                  # neck 0.8 rad left of the head
        self.feed(0.01, yaw=0.0)
        before = self.g.out[0]
        self.feed(0.02, yaw=0.05)                  # head turns 0.05 rad left in 10 ms (286 deg/s)
        ramp_step = math.radians(45) * 0.01
        # the head's movement arrives in full; the old gap closes one slow step
        self.assertAlmostEqual(self.g.out[0] - before, 0.05 - ramp_step, 4)
        self.assertTrue(self.g.ramping)

    def test_ramp_gap_closes_while_head_keeps_moving(self):
        self.g.arm(0.0, 0.8, 0.0)
        t, yaw = 0.0, 0.0
        for _ in range(300):                       # head sweeps at 60 deg/s, faster than the ramp
            t += 0.01
            yaw = math.sin(t * 2.0) * 0.5
            self.feed(t, yaw=yaw)
        self.assertFalse(self.g.ramping)
        self.assertAlmostEqual(self.g.out[0], yaw, 1)

    def test_ramp_ends_then_fast_rate(self):
        self.g.arm(0.0, 0.0, 0.0)
        t = 0.0
        for _ in range(200):
            t += 0.01
            self.feed(t, yaw=0.5)
        self.assertFalse(self.g.ramping)
        self.assertAlmostEqual(self.g.out[0], 0.5, 3)
        before = self.g.out[0]
        t += 0.01
        self.feed(t, yaw=-0.9)                      # sudden head turn
        moved = before - self.g.out[0]
        self.assertAlmostEqual(moved, math.radians(360) * 0.01, 4)

    def test_clamped_to_robot_limits(self):
        self.g.arm(0.0, 0.0, 0.0)
        self.g.ramping = False
        t = 0.0
        for _ in range(300):
            t += 0.01
            self.feed(t, yaw=2.5, pitch=-1.2)
        self.assertAlmostEqual(self.g.out[0], 1.2, 5)
        self.assertAlmostEqual(self.g.out[1], -0.3, 5)

    def test_recenter_is_yaw_only(self):
        self.feed(0.0, yaw=0.6, pitch=0.2)
        ok, _ = self.g.recenter(0.0)
        self.assertTrue(ok)
        self.g.arm(0.0, 0.0, 0.2)
        self.g.ramping = False
        t = 0.0
        for _ in range(100):
            t += 0.01
            self.feed(t, yaw=0.6, pitch=0.2)
        self.assertAlmostEqual(self.g.out[0], 0.0, 4)   # facing direction = center
        self.assertAlmostEqual(self.g.out[1], 0.2, 4)   # pitch untouched

    def test_recenter_flag_in_packet(self):
        _, rec = self.g.on_quest_packet(packet(1, quat(yaw=0.4), flags=1), 0.0)
        self.assertTrue(rec)
        self.assertAlmostEqual(self.g.yaw_offset, 0.4, 5)

    def test_recenter_needs_tracking_and_expires(self):
        self.assertFalse(self.g.recenter(0.0)[0])
        self.feed(0.0, yaw=0.1)
        self.assertTrue(self.g.recenter(0.1)[0])
        self.assertTrue(self.g.recenter_recent(20.0))
        self.assertFalse(self.g.recenter_recent(31.0))

    def test_stale_dropped(self):
        self.g.arm(0.0, 0.0, 0.0)
        pkt, _ = self.g.on_quest_packet(packet(1, quat(yaw=0.1)), 0.01, age_ms=150)
        self.assertIsNone(pkt)
        self.assertEqual(self.g.n["stale"], 1)
        pkt, _ = self.g.on_quest_packet(packet(2, quat(yaw=0.1)), 0.02, age_ms=20)
        self.assertIsNotNone(pkt)

    def test_bad_packets_counted(self):
        self.g.arm(0.0, 0.0, 0.0)
        self.assertIsNone(self.g.on_quest_packet(b"short", 0.0)[0])
        nan = struct.pack(QUEST_FMT, 1, 0, 0.0, float("nan"), 0, 0, 1)
        self.assertIsNone(self.g.on_quest_packet(nan, 0.0)[0])
        self.assertEqual(self.g.n["quest_bad"], 2)

    def test_source_isolation(self):
        self.g.source = "manual"
        self.g.arm(0.0, 0.0, 0.0)
        self.assertIsNone(self.feed(0.01, yaw=0.5))      # Quest ignored on manual
        self.g.set_manual(0.3, 0.1)
        self.assertIsNotNone(self.g.manual_tick(0.02, 5.0))
        self.g.source = "quest"
        self.assertIsNone(self.g.manual_tick(0.03, 6.0))  # sliders ignored on Quest

    def test_seq_and_time_copied(self):
        self.g.arm(0.0, 0.0, 0.0)
        pkt, _ = self.g.on_quest_packet(packet(77, quat(), t=123456.5), 0.01)
        seq, _, t, _, _ = unpack(pkt)
        self.assertEqual((seq, t), (77, 123456.5))

    def test_disarm_stops_output(self):
        self.g.arm(0.0, 0.0, 0.0)
        self.assertIsNotNone(self.feed(0.01, yaw=0.1))
        self.g.disarm()
        self.assertIsNone(self.feed(0.02, yaw=0.1))


if __name__ == "__main__":
    unittest.main()
