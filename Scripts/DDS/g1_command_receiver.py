"""Receive Unitree run commands and apply them on Isaac Sim's GUI thread."""

import json
import math
import sys
import threading
import time


DOMAIN_ID = 1
TOPIC = "rt/run_command/cmd"
_active_receiver = None


def decode_command(payload):
    """Read the same four-value String_ payload as Unitree's keyboard sender."""
    values = json.loads(payload)
    if not isinstance(values, list) or len(values) != 4:
        raise ValueError("Expected [forward, sideways, yaw_rate, height]")
    if any(type(value) not in (int, float) for value in values):
        raise ValueError("Command values must be numbers")
    try:
        command = tuple(float(value) for value in values)
    except OverflowError as error:
        raise ValueError("Command values must be finite") from error
    if not all(math.isfinite(value) for value in command):
        raise ValueError("Command values must be finite")
    if command[3] <= 0:
        raise ValueError("Requested body height must be positive")
    return command


class G1CommandReceiver:
    """DDS callbacks store requests; only GUI updates call balance.set_command."""

    def __init__(self, balance, timeout=0.5):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Command timeout must be finite and positive")
        self.balance = balance
        self.timeout = timeout
        self._height = float(balance.command[3])
        self._lock = threading.Lock()
        self._latest = None
        self._pending_error = None
        self._warned_invalid = False
        self._accepting = False
        self._subscriber = None
        self._update_subscription = None
        self._last_command = None
        self._reported_connection = False

    def start(self):
        import carb
        import omni.kit.app
        import omni.timeline
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

        self._timeline = omni.timeline.get_timeline_interface()
        ChannelFactoryInitialize(DOMAIN_ID)
        self._subscriber = ChannelSubscriber(TOPIC, String_)
        self._accepting = True
        try:
            self._subscriber.Init(self._on_message, 1)
            self._send((0.0, 0.0, 0.0, self._height))
            self._update_subscription = (
                omni.kit.app.get_app().get_update_event_stream()
                .create_subscription_to_pop(self._on_update, name="g1_dds_commands")
            )
        except Exception:
            self.stop()
            raise
        carb.log_warn(
            f"G1 DDS input listening: domain={DOMAIN_ID}, topic={TOPIC}; "
            f"command timeout={self.timeout:.2f}s"
        )

    def _on_message(self, message):
        # This callback runs on the SDK's reader thread. Do not call simulator
        # APIs or balance.set_command() here.
        try:
            command = decode_command(message.data)
        except (ValueError, TypeError, AttributeError) as error:
            with self._lock:
                if self._accepting and not self._warned_invalid:
                    self._pending_error = str(error)
                    self._warned_invalid = True
            return
        with self._lock:
            if self._accepting:
                self._latest = (command, time.monotonic())

    def _send(self, command):
        if command != self._last_command:
            self.balance.set_command(
                forward=command[0], sideways=command[1],
                yaw_rate=command[2], height=command[3],
            )
            self._height = command[3]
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
            with self._lock:
                latest = self._latest
                error, self._pending_error = self._pending_error, None
                if not self._timeline.is_playing():
                    self._latest = None
                    latest = None
            if error is not None:
                carb.log_warn(f"G1 DDS input ignored an invalid command: {error}")
            if latest is None or time.monotonic() - latest[1] > self.timeout:
                self._send((0.0, 0.0, 0.0, self._height))
                return
            self._send(latest[0])
            if not self._reported_connection:
                carb.log_warn("G1 DDS input: receiving movement commands")
                self._reported_connection = True
        except Exception as error:
            self.stop()
            carb.log_error(f"G1 DDS input stopped: {error}")

    def stop(self):
        """Close communications and request standing; keep balancing active."""
        global _active_receiver
        with self._lock:
            self._accepting = False
            self._latest = None
        self._update_subscription = None
        subscriber, self._subscriber = self._subscriber, None
        try:
            if subscriber is not None:
                subscriber.Close()
        finally:
            self._send((0.0, 0.0, 0.0, self._height))
            if _active_receiver is self:
                _active_receiver = None


def start(timeout=0.5):
    """Attach DDS input to the existing controller without restarting physics."""
    global _active_receiver
    main = sys.modules.get("main")
    balance = getattr(main, "balance", None)
    if (
        balance is None or not balance.running
        or not balance.controller.robot.is_physics_handle_valid()
    ):
        raise RuntimeError("Run the working robot startup first, then attach DDS input")
    # Only one of our input sources should write the movement request.
    keyboard = sys.modules.get("Control.g1_input")
    if keyboard is not None:
        keyboard.stop()
    stop()
    receiver = G1CommandReceiver(balance, timeout=timeout)
    receiver.start()
    _active_receiver = receiver
    return receiver


def stop():
    if _active_receiver is not None:
        _active_receiver.stop()


if __name__ == "__main__":
    start()
