"""Keyboard movement requests for the existing scene balance controller.

Run inside Isaac Sim after robot startup:
    from Control import g1_input
    g1_input.start()

This module only calls balance.set_command(). It does not initialize the robot,
change physics, evaluate ONNX, or advance simulation. A separate Python process
needs a receiver in Isaac Sim rather than importing the simulator's main module.
"""

import math
import sys


_active_input = None


class G1KeyboardInput:
    """Read held keys on GUI updates and request body-frame movement."""

    def __init__(self, balance, forward_speed, sideways_speed, yaw_speed, height):
        import carb.input
        import omni.appwindow
        import omni.timeline

        values = (forward_speed, sideways_speed, yaw_speed, height)
        if not all(math.isfinite(value) and value >= 0 for value in values):
            raise ValueError("Speeds and height must be finite and nonnegative")
        self.balance = balance
        self.forward_speed = forward_speed
        self.sideways_speed = sideways_speed
        self.yaw_speed = yaw_speed
        self.height = height
        self.timeline = omni.timeline.get_timeline_interface()
        self.input = carb.input.acquire_input_interface()
        window = omni.appwindow.get_default_app_window()
        if window is None:
            raise RuntimeError("Keyboard input requires an Isaac Sim GUI window")
        self.keyboard = window.get_keyboard()
        if self.keyboard is None:
            raise RuntimeError("No GUI keyboard device is available")
        self.keys = carb.input.KeyboardInput
        self._subscription = None
        self._last_command = None

    def start(self):
        import carb
        import omni.kit.app

        self._send(0.0, 0.0, 0.0)
        self._subscription = (
            omni.kit.app.get_app().get_update_event_stream()
            .create_subscription_to_pop(self._on_update, name="g1_keyboard_input")
        )
        carb.log_warn(
            "G1 keyboard ready: click the viewport; W/S forward/back, "
            "A/D sideways, Q/E turn. Release keys to stand. Esc disconnects."
        )

    def _held(self, key):
        return int(self.input.get_keyboard_value(self.keyboard, key) > 0.5)

    def _send(self, forward, sideways, yaw_rate):
        command = (forward, sideways, yaw_rate, self.height)
        if command != self._last_command:
            self.balance.set_command(
                forward=forward, sideways=sideways,
                yaw_rate=yaw_rate, height=self.height,
            )
            self._last_command = command

    def _on_update(self, event):
        import carb

        try:
            main = sys.modules.get("main")
            if (
                getattr(main, "balance", None) is not self.balance
                or not self.balance.running
                or not self.balance.controller.robot.is_physics_handle_valid()
            ):
                self.stop()
                return
            if self._held(self.keys.ESCAPE):
                self.stop()
                return
            if not self.timeline.is_playing():
                self._send(0.0, 0.0, 0.0)
                return
            self._send(
                self.forward_speed * (self._held(self.keys.W) - self._held(self.keys.S)),
                self.sideways_speed * (self._held(self.keys.A) - self._held(self.keys.D)),
                self.yaw_speed * (self._held(self.keys.Q) - self._held(self.keys.E)),
            )
        except Exception as error:
            self.stop()
            carb.log_error(f"G1 keyboard input stopped: {error}")

    def stop(self):
        """Detach input and request zero motion; keep policy balancing active."""
        global _active_input
        import carb

        self._subscription = None
        self._last_command = None
        self._send(0.0, 0.0, 0.0)
        if _active_input is self:
            _active_input = None
        carb.log_warn("G1 keyboard disconnected; zero movement requested")


def start(forward_speed=0.15, sideways_speed=0.10, yaw_speed=0.30, height=0.8):
    """Attach keyboard input to the initialized main.balance; replace old input.

    Speeds are m/s, yaw speed is rad/s, and height is metres regardless of the
    stage's distance units. This function does not restart robot startup.
    """
    global _active_input

    main = sys.modules.get("main")
    balance = getattr(main, "balance", None)
    if (
        balance is None or not balance.running
        or not balance.controller.robot.is_physics_handle_valid()
    ):
        raise RuntimeError(
            "Run the working robot startup first, then attach keyboard input "
            "while playing or paused. Do not press Stop between these steps."
        )
    dds_input = sys.modules.get("DDS.g1_command_receiver")
    if dds_input is not None:
        dds_input.stop()
    stop()
    listener = G1KeyboardInput(
        balance, forward_speed, sideways_speed, yaw_speed, height
    )
    try:
        listener.start()
    except Exception:
        listener.stop()
        raise
    _active_input = listener
    return listener


def stop():
    """Disconnect this module's current input without stopping balancing."""
    if _active_input is not None:
        _active_input.stop()


if __name__ == "__main__":
    start()
