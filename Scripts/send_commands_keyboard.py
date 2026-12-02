#!/usr/bin/env python3
"""External keyboard sender using Unitree's domain-1 run-command DDS topic."""

import argparse
import json
import math
import threading
import time


DOMAIN_ID = 1
TOPIC = "rt/run_command/cmd"
UPDATE_PERIOD = 0.02
RAMP_INCREMENT = 0.05


class KeyboardCommands:
    """Match Unitree's 50 Hz command ramp independently of DDS publishing."""

    def __init__(self, forward_speed=1.0, sideways_speed=0.5, yaw_speed=1.57,
                 backward_speed=0.6):
        if not all(math.isfinite(value) and value > 0 for value in (
            forward_speed, sideways_speed, yaw_speed, backward_speed
        )):
            raise ValueError("Speed limits must be finite and positive")
        self.forward_speed = forward_speed
        self.sideways_speed = sideways_speed
        self.yaw_speed = yaw_speed
        self.backward_speed = backward_speed
        self._keys = set()
        self._command = [0.0, 0.0, 0.0, 0.8]
        self._lock = threading.Lock()
        self.finished = threading.Event()

    def on_press(self, key):
        name = getattr(key, "char", None)
        if name is None:
            return
        name = name.lower()
        if name == "q":
            self.finished.set()
            return False
        with self._lock:
            self._keys.add(name)

    def on_release(self, key):
        name = getattr(key, "char", None)
        if name is not None:
            with self._lock:
                self._keys.discard(name.lower())

    def update(self):
        """Advance one 20 ms tick: +/−0.05 held, 0.10 toward zero released.

        These increments, limits, and positive-key priority match the original
        Unitree sender. Signs here are already in the outgoing command frame.
        """
        with self._lock:
            for index, positive, negative, lower, upper in (
                (0, "w", "s", -self.backward_speed, self.forward_speed),
                (1, "a", "d", -self.sideways_speed, self.sideways_speed),
                (2, "z", "x", -self.yaw_speed, self.yaw_speed),
            ):
                value = self._command[index]
                if positive in self._keys:
                    value = min(value + RAMP_INCREMENT, upper)
                elif negative in self._keys:
                    value = max(value - RAMP_INCREMENT, lower)
                elif value > 0:
                    value = max(0.0, value - 2 * RAMP_INCREMENT)
                elif value < 0:
                    value = min(0.0, value + 2 * RAMP_INCREMENT)
                self._command[index] = round(value, 3)

            height = self._command[3]
            if "c" in self._keys:
                height = max(0.3, height - RAMP_INCREMENT)
            else:
                height = min(0.8, height + 2 * RAMP_INCREMENT)
            self._command[3] = round(height, 3)
            return self._command.copy()

    def command(self):
        """Read the current command without advancing the ramp."""
        with self._lock:
            return self._command.copy()


def positive_number(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("Expected a finite positive number")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--forward-speed", type=positive_number, default=1.0,
                        help="Forward speed cap in m/s (default: 1.0)")
    parser.add_argument("--backward-speed", type=positive_number, default=0.6,
                        help="Backward speed cap in m/s (default: 0.6)")
    parser.add_argument("--sideways-speed", type=positive_number, default=0.5,
                        help="Sideways speed cap in m/s (default: 0.5)")
    parser.add_argument("--yaw-speed", type=positive_number, default=1.57,
                        help="Turning speed cap in rad/s (default: 1.57)")
    args = parser.parse_args()

    from pynput import keyboard
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher
    from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

    ChannelFactoryInitialize(DOMAIN_ID)
    publisher = ChannelPublisher(TOPIC, String_)
    publisher.Init()
    commands = KeyboardCommands(
        args.forward_speed, args.sideways_speed, args.yaw_speed, args.backward_speed
    )
    listener = keyboard.Listener(on_press=commands.on_press, on_release=commands.on_release)

    print(f"DDS keyboard sender: domain={DOMAIN_ID}, topic={TOPIC}")
    print("W/S forward/back; A/D sideways; Z/X turn; C crouch; Q quit")
    print("Hold keys to ramp up. Release to ramp back to standing. Ctrl+C also quits.")
    print("Ramp: 0.05 per 20 ms held; 0.10 per 20 ms toward zero on release.")
    print("Command units: m/s, m/s, rad/s, metres.")
    previous = None
    try:
        listener.start()
        while not commands.finished.is_set() and listener.is_alive():
            command = commands.update()
            publisher.Write(String_(data=json.dumps(command, allow_nan=False)))
            if command != previous:
                print(f"command={command}")
                previous = command
            commands.finished.wait(UPDATE_PERIOD)  # 50 Hz, including zero commands.
    except KeyboardInterrupt:
        pass
    finally:
        commands.finished.set()
        listener.stop()
        try:
            # Repeat the final standing request; the receiver also times out
            # to zero motion if the process terminates without this cleanup.
            for _ in range(3):
                publisher.Write(String_(data="[0.0, 0.0, 0.0, 0.8]"))
                time.sleep(0.02)
        finally:
            publisher.Close()
        print("Keyboard sender stopped; zero movement requested.")


if __name__ == "__main__":
    main()
