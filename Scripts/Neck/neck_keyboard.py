from __future__ import annotations

import math
from typing import Dict, Tuple

from .protocol import FLAG_ARMED, PoseCommand


class NeckKeyboard:
    def __init__(self, watchdog, limits: Dict[str, Tuple[float, float]], speed_deg_s: float = 60.0,
                 start: Tuple[float, float] = (0.0, 0.0)):
        # Keep the target in radians, starting where the neck is; no Kit imports so tests can build it.
        self._watchdog = watchdog
        self._limits = {axis: tuple(limits[axis]) for axis in ("yaw", "pitch")}
        self._speed = math.radians(speed_deg_s)
        self.yaw, self.pitch = start
        self._seq = 0
        self._subscription = None

    def start(self) -> None:
        # Mark the link up, then read the keys on every app update.
        import carb.input
        import omni.appwindow
        import omni.kit.app

        window = omni.appwindow.get_default_app_window()
        if window is None or window.get_keyboard() is None:
            raise RuntimeError("Neck keyboard needs the Isaac Sim GUI window")
        self._input = carb.input.acquire_input_interface()
        self._keyboard = window.get_keyboard()
        self._keys = carb.input.KeyboardInput
        self._watchdog.on_link(True)
        self._subscription = (
            omni.kit.app.get_app().get_update_event_stream()
            .create_subscription_to_pop(self._on_update, name="neck_keyboard")
        )

    def stop(self) -> None:
        # Stop reading keys and mark the link down (the watchdog centers after 2 s if the driver still runs).
        self._subscription = None
        self._watchdog.on_link(False)

    def _held(self, key) -> int:
        # 1 while the key is down, else 0 (same as g1_input.py).
        return int(self._input.get_keyboard_value(self._keyboard, key) > 0.5)

    def advance(self, dt: float, left=0, right=0, up=0, down=0, home=0) -> PoseCommand:
        # Move the target from the held keys, clamp it (no wind-up past a limit), return the pose to send.
        if home:
            self.yaw, self.pitch = 0.0, 0.0
        else:
            step = self._speed * dt
            self.yaw = min(max(self.yaw + step * (left - right), self._limits["yaw"][0]), self._limits["yaw"][1])
            self.pitch = min(max(self.pitch + step * (up - down), self._limits["pitch"][0]), self._limits["pitch"][1])
        self._seq += 1
        # Always armed: pressing a key is the operator's intent (the robot gets this flag from the PC).
        return PoseCommand(seq=self._seq, flags=FLAG_ARMED, t_quest_ms=0.0, yaw=self.yaw, pitch=self.pitch)

    def _on_update(self, event) -> None:
        # Update callback: read the arrows and Home, send one pose; stop on an error.
        try:
            k = self._keys
            cmd = self.advance(
                event.payload["dt"],
                left=self._held(k.LEFT), right=self._held(k.RIGHT),
                up=self._held(k.UP), down=self._held(k.DOWN), home=self._held(k.HOME),
            )
            self._watchdog.on_pose(cmd)
        except Exception as error:
            import carb

            self.stop()
            carb.log_error(f"Neck keyboard stopped: {error}")
