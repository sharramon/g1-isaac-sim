# Copied from AICPS/G1_teleoperation_robot, branch developer,
# neck/neck_agent/watchdog.py (last changed in 4fa54e6, 2026-11-05).
# Only change here: the one-line comments on each method. Keep the logic identical so the
# sim neck behaves like the robot's; re-copy (and re-add the comments) if the robot's changes.

"""Decides, every driver tick, whether the neck tracks the head, holds still, or returns to center.

Rules (timeouts come from shared/constants.json):
  * not armed, or no pose for robot_hold ms        -> HOLD (stay at the last goal)
  * no link to the PC for robot_center ms          -> CENTER (slowly)
  * a `center` command, or shutting down           -> CENTER until armed again
  * otherwise                                      -> TRACK the latest pose
"""
from __future__ import annotations

import threading
import time
from typing import Callable, Dict, Optional, Tuple

TRACK = "track"
HOLD = "hold"
CENTER = "center"


class Watchdog:
    def __init__(self, hold_after_s: float, center_after_s: float,
                 clock: Callable[[], float] = time.monotonic):
        # Set the two timeouts; clock is swappable so tests can fake time. Starts unlinked, unarmed.
        self._hold_after = hold_after_s
        self._center_after = center_after_s
        self._clock = clock
        self._lock = threading.Lock()
        self._armed = False
        self._target: Optional[Dict[str, float]] = None
        self._last_pose: Optional[float] = None
        self._linked = False
        self._unlinked_since = clock()
        self._center_requested = False

    # --- inputs (called from any thread) ---------------------------------

    def on_pose(self, cmd) -> None:
        # New head pose: store yaw/pitch as the target, note when it arrived, update armed.
        with self._lock:
            self._set_armed(cmd.armed)
            self._target = {"yaw": cmd.yaw, "pitch": cmd.pitch}
            self._last_pose = self._clock()

    def on_armed(self, armed: bool) -> None:
        # Arm or disarm without a new pose (the PC's arm switch).
        with self._lock:
            self._set_armed(armed)

    def on_link(self, up: bool) -> None:
        # Link to the PC came up or went down; going down disarms and starts the centre timer.
        with self._lock:
            if not up:
                if self._linked:
                    self._unlinked_since = self._clock()
                self._armed = False
            self._linked = up

    def request_center(self) -> None:
        # Ask to go back to centre now; disarms until armed again.
        with self._lock:
            self._center_requested = True
            self._armed = False

    def _set_armed(self, armed: bool) -> None:  # caller holds the lock
        # Record armed; arming again cancels a pending centre request.
        if armed and not self._armed:
            self._center_requested = False
        self._armed = armed

    # --- output (called by the driver thread) ----------------------------

    def decide(self) -> Tuple[str, Optional[Dict[str, float]]]:
        # Called every driver step: return (TRACK, target), (HOLD, None) or (CENTER, None).
        now = self._clock()
        with self._lock:
            if self._center_requested:
                return CENTER, None
            if not self._linked and now - self._unlinked_since >= self._center_after:
                return CENTER, None
            if not self._armed or self._target is None or self._last_pose is None:
                return HOLD, None
            if now - self._last_pose > self._hold_after:
                return HOLD, None
            return TRACK, dict(self._target)
