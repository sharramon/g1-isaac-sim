"""The pose message every neck input sends to the watchdog, and the shared timeouts.

PoseCommand and FLAG_ARMED are copied from AICPS/G1_teleoperation_robot, branch developer,
neck/neck_agent/protocol.py, so sim inputs (keyboard now, ROS later) send exactly what the
robot's packet decoder produces. Packet parsing itself isn't needed inside Isaac Sim.
"""
from __future__ import annotations

from dataclasses import dataclass

FLAG_ARMED = 1

# From the desktop repo's docs/neck/constants.json, "timeouts_ms" (the robot copies it to shared/).
ROBOT_HOLD_S = 0.250     # robot_hold: no pose for this long -> hold still
ROBOT_CENTER_S = 2.000   # robot_center: no link for this long -> go back to center


@dataclass(frozen=True)
class PoseCommand:
    seq: int
    flags: int
    t_quest_ms: float
    yaw: float    # radians, positive = look left
    pitch: float  # radians, positive = look up

    @property
    def armed(self) -> bool:
        # Armed is bit 0 of flags, as in the robot's packet.
        return bool(self.flags & FLAG_ARMED)
