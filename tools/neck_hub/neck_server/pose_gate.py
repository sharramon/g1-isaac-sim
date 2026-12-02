"""Pose gate — the only path from a head pose to the neck motors.

Pure logic, no I/O: the caller passes packets and the time in, and gets the
24-byte robot packet (or None) back. That keeps every safety rule in one
testable place (tests/test_pose_gate.py).

Rules:
  * Nothing is forwarded unless armed.
  * Head quaternion -> yaw/pitch (roll dropped), yaw measured from the
    recenter direction, pitch absolute.
  * The command is clamped to the limits the robot announced and its rate
    of change is limited. Right after Arm the gap between the neck's angle
    and the head pose closes slowly, so nothing snaps; head movement during
    that ramp is still followed at full speed.
  * Samples older than pose_stale are dropped.
"""

import math
import struct

QUEST_FMT = "<IIdffff"     # seq, flags, t_quest_ms, qx, qy, qz, qw
ROBOT_FMT = "<IIdff"       # seq, flags, t_quest_ms, yaw, pitch
QUEST_SIZE = struct.calcsize(QUEST_FMT)
ROBOT_SIZE = struct.calcsize(ROBOT_FMT)
FLAG_RECENTER = 1          # Quest -> PC
FLAG_ARMED = 1             # PC -> robot

HEAD_FRESH_S = 0.5         # a head sample this recent counts as "the Quest is tracking"


def quat_to_yaw_pitch(qx, qy, qz, qw):
    """WebXR orientation (right-handed, +X right, +Y up, -Z forward) to
    (yaw, pitch) in radians: yaw positive = look left, pitch positive = look
    up. Returns None for a non-finite or zero quaternion."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(n) or n < 1e-6:
        return None
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    # f = the forward vector (0, 0, -1) rotated by the quaternion
    fx = -2.0 * (qx * qz + qw * qy)
    fy = 2.0 * (qw * qx - qy * qz)
    fz = -(1.0 - 2.0 * (qx * qx + qy * qy))
    yaw = math.atan2(-fx, -fz)
    pitch = math.asin(max(-1.0, min(1.0, fy)))
    return yaw, pitch


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


class PoseGate:
    def __init__(self, gate_cfg, pose_stale_ms):
        self.max_rate = math.radians(gate_cfg["max_rate_deg_s"])
        self.ramp_rate = math.radians(gate_cfg["ramp_rate_deg_s"])
        self.ramp_done = math.radians(gate_cfg["ramp_done_deg"])
        self.recenter_valid_s = gate_cfg["recenter_valid_s"]
        self.pose_stale_ms = pose_stale_ms

        self.limits = None            # {"yaw": (lo, hi), "pitch": (lo, hi)} from the robot's hello
        self.source = "quest"         # "quest" | "manual"
        self.armed = False
        self.ramping = False
        self.ramp_off = None          # (yaw, pitch) of the Arm-time gap still to close
        self.yaw_offset = 0.0
        self.recenter_t = None        # when the last recenter happened
        self.head = None              # (yaw_raw, pitch_raw, t) latest Quest head sample
        self.manual = (0.0, 0.0)      # slider target
        self.out = None               # (yaw, pitch) last command sent
        self.out_t = 0.0
        self.target = None            # (yaw, pitch) where the source wants the neck, after clamping
        self._manual_seq = 0
        self.n = {"quest_in": 0, "quest_bad": 0, "stale": 0, "out": 0}

    # ------------------------------------------------------------- setup
    def set_limits(self, limits):
        """limits = the robot hello's {"yaw": [lo, hi], "pitch": [lo, hi]} (radians)."""
        try:
            lim = {k: (float(limits[k][0]), float(limits[k][1])) for k in ("yaw", "pitch")}
        except (KeyError, TypeError, ValueError, IndexError):
            self.limits = None
            return False
        if not all(math.isfinite(v) for pair in lim.values() for v in pair) or \
                any(lo > hi for lo, hi in lim.values()):
            self.limits = None
            return False
        self.limits = lim
        return True

    def clamp(self, yaw, pitch):
        lim = self.limits
        return (_clamp(yaw, *lim["yaw"]), _clamp(pitch, *lim["pitch"]))

    def set_manual(self, yaw, pitch):
        if not (math.isfinite(yaw) and math.isfinite(pitch)):
            return False
        self.manual = (yaw, pitch)
        return True

    # ---------------------------------------------------------- recenter
    def head_fresh(self, now):
        return self.head is not None and (now - self.head[2]) <= HEAD_FRESH_S

    def head_relative(self):
        """The latest head sample as (yaw from the recenter direction, pitch)."""
        return (_wrap(self.head[0] - self.yaw_offset), self.head[1])

    def recenter(self, now):
        """The direction the operator faces now becomes straight ahead
        (yaw only; pitch stays referenced to gravity)."""
        if not self.head_fresh(now):
            return False, "No head tracking from the Quest yet, so there is nothing to recenter on."
        self.yaw_offset = self.head[0]
        self.recenter_t = now
        return True, ""

    def recenter_recent(self, now):
        return self.recenter_t is not None and (now - self.recenter_t) <= self.recenter_valid_s

    # -------------------------------------------------------- arm/disarm
    def arm(self, now, robot_yaw, robot_pitch):
        """Start from the neck's current angle and ramp to the head pose."""
        self.out = (robot_yaw, robot_pitch)
        self.out_t = now
        self.ramping = True
        self.ramp_off = None          # measured on the first step, once the target is known
        self.armed = True

    def disarm(self):
        self.armed = False
        self.ramping = False
        self.ramp_off = None

    # ------------------------------------------------------------ inputs
    def on_quest_packet(self, data, now, age_ms=None):
        """One 32-byte Quest packet. age_ms = how old the sample is on the
        PC's clock (None while the clock offset is still unknown).
        Returns (robot_packet or None, recenter_requested)."""
        if len(data) != QUEST_SIZE:
            self.n["quest_bad"] += 1
            return None, False
        seq, flags, t_quest_ms, qx, qy, qz, qw = struct.unpack(QUEST_FMT, data)
        yp = quat_to_yaw_pitch(qx, qy, qz, qw)
        if yp is None or not math.isfinite(t_quest_ms):
            self.n["quest_bad"] += 1
            return None, False
        self.n["quest_in"] += 1
        self.head = (yp[0], yp[1], now)
        recenter = bool(flags & FLAG_RECENTER)
        if recenter:
            self.recenter(now)
        if not self.armed or self.source != "quest" or self.limits is None:
            return None, recenter
        if age_ms is not None and age_ms > self.pose_stale_ms:
            self.n["stale"] += 1
            return None, recenter
        yaw, pitch = self._step((_wrap(yp[0] - self.yaw_offset), yp[1]), now)
        return self._pack(seq, t_quest_ms, yaw, pitch), recenter

    def manual_tick(self, now, wall_ms):
        """Called at manual_rate_hz. Returns a robot packet while the slider
        source is armed, else None."""
        if not self.armed or self.source != "manual" or self.limits is None:
            return None
        yaw, pitch = self._step(self.manual, now)
        self._manual_seq = (self._manual_seq + 1) & 0xFFFFFFFF
        return self._pack(self._manual_seq, wall_ms, yaw, pitch)

    # ---------------------------------------------------------- internals
    def _step(self, target, now):
        target = self.clamp(*target)
        self.target = target
        dt = _clamp(now - self.out_t, 0.0, 0.1)
        self.out_t = now
        want = target
        if self.ramping:
            # Aim at the target plus the gap left over from Arm, and shrink that
            # gap at ramp_rate: the gap closes gently, the operator's movement
            # passes straight through.
            if self.ramp_off is None:
                self.ramp_off = tuple(o - t for o, t in zip(self.out, target))
            r = self.ramp_rate * dt
            self.ramp_off = tuple(g - _clamp(g, -r, r) for g in self.ramp_off)
            want = tuple(t + g for t, g in zip(target, self.ramp_off))
        step = self.max_rate * dt
        out = tuple(o + _clamp(w - o, -step, step) for o, w in zip(self.out, want))
        # The neck may have been outside the limits when armed; never command that.
        self.out = self.clamp(*out)
        if self.ramping and all(abs(g) <= self.ramp_done for g in self.ramp_off):
            self.ramping = False
            self.ramp_off = None
        return self.out

    def _pack(self, seq, t_quest_ms, yaw, pitch):
        self.n["out"] += 1
        return struct.pack(ROBOT_FMT, seq, FLAG_ARMED, t_quest_ms, yaw, pitch)
