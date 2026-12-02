"""Offline checks for DDS command handoff, timeout, cleanup, and keyboard data."""

import importlib
import json
import sys
import threading
import unittest
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "Scripts"))
receiver_module = importlib.import_module("DDS.g1_command_receiver")
sender_module = importlib.import_module("send_commands_keyboard")


class DDSInputCheck(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.playing = True
        self.calls = []
        self.balance = SimpleNamespace(
            command=(0.0, 0.0, 0.0, 0.8), running=True,
            controller=SimpleNamespace(
                robot=SimpleNamespace(is_physics_handle_valid=lambda: True)
            ),
        )

        def set_command(**command):
            self.calls.append((threading.get_ident(), command))
            self.balance.command = tuple(command[name] for name in (
                "forward", "sideways", "yaw_rate", "height"
            ))

        self.balance.set_command = set_command
        self.main = ModuleType("main")
        self.main.balance = self.balance
        carb = ModuleType("carb")
        carb.log_warn = Mock()
        carb.log_error = Mock()
        self.carb = carb
        omni = ModuleType("omni")
        omni.timeline = ModuleType("omni.timeline")
        omni.timeline.get_timeline_interface = lambda: SimpleNamespace(
            is_playing=lambda: self.playing
        )
        omni.kit = ModuleType("omni.kit")
        omni.kit.app = ModuleType("omni.kit.app")
        stream = SimpleNamespace(create_subscription_to_pop=Mock(return_value=object()))
        omni.kit.app.get_app = lambda: SimpleNamespace(get_update_event_stream=lambda: stream)
        self.factory = Mock()
        self.subscriber = Mock()
        self.subscriber_type = Mock(return_value=self.subscriber)
        channel = ModuleType("unitree_sdk2py.core.channel")
        channel.ChannelFactoryInitialize = self.factory
        channel.ChannelSubscriber = self.subscriber_type
        strings = ModuleType("unitree_sdk2py.idl.std_msgs.msg.dds_")
        strings.String_ = type("String_", (), {})
        self.string_type = strings.String_
        self.modules = patch.dict(sys.modules, {
            "main": self.main, "carb": carb,
            "omni": omni, "omni.timeline": omni.timeline,
            "omni.kit": omni.kit, "omni.kit.app": omni.kit.app,
            "unitree_sdk2py": ModuleType("unitree_sdk2py"),
            "unitree_sdk2py.core": ModuleType("unitree_sdk2py.core"),
            "unitree_sdk2py.core.channel": channel,
            "unitree_sdk2py.idl": ModuleType("unitree_sdk2py.idl"),
            "unitree_sdk2py.idl.std_msgs": ModuleType("unitree_sdk2py.idl.std_msgs"),
            "unitree_sdk2py.idl.std_msgs.msg": ModuleType("unitree_sdk2py.idl.std_msgs.msg"),
            "unitree_sdk2py.idl.std_msgs.msg.dds_": strings,
            "Control.g1_input": SimpleNamespace(stop=Mock()),
        })
        self.modules.start()
        self.addCleanup(self.modules.stop)
        clock = patch.object(receiver_module.time, "monotonic", lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.receiver = receiver_module.G1CommandReceiver(self.balance)
        self.receiver.start()
        self.addCleanup(self.receiver.stop)

    def message(self, data):
        self.receiver._on_message(SimpleNamespace(data=data))

    def update(self):
        self.receiver._on_update(None)

    def test_matches_unitree_wire_contract(self):
        self.assertEqual(sender_module.DOMAIN_ID, receiver_module.DOMAIN_ID)
        self.assertEqual(sender_module.TOPIC, receiver_module.TOPIC)
        self.factory.assert_called_once_with(1)
        self.subscriber_type.assert_called_once_with("rt/run_command/cmd", self.string_type)
        self.subscriber.Init.assert_called_once_with(self.receiver._on_message, 1)
        self.message("[0.2, -0.1, 0.4, 0.8]")
        self.update()
        self.assertEqual(self.balance.command, (0.2, -0.1, 0.4, 0.8))

    def test_reader_thread_never_calls_simulator_and_latest_command_wins(self):
        count = len(self.calls)
        worker = threading.Thread(target=lambda: (
            self.message("[0.1, 0, 0, 0.8]"),
            self.message("[0.3, 0, -0.2, 0.8]"),
        ))
        worker.start()
        worker.join(timeout=2)
        self.assertFalse(worker.is_alive())
        self.assertEqual(len(self.calls), count)
        self.update()
        self.assertEqual(self.balance.command, (0.3, 0, -0.2, 0.8))
        self.assertEqual(self.calls[-1][0], threading.get_ident())

    def test_timeout_stands_and_fresh_command_resumes(self):
        self.message("[0.2, 0, 0, 0.6]")
        self.update()
        self.now += 0.51
        self.update()
        self.assertEqual(self.balance.command, (0, 0, 0, 0.6))
        self.assertTrue(self.balance.running)
        self.message("[-0.1, 0, 0, 0.8]")
        self.update()
        self.assertEqual(self.balance.command, (-0.1, 0, 0, 0.8))

    def test_invalid_messages_do_not_refresh_timeout(self):
        self.message("[0.2, 0, 0, 0.8]")
        self.update()
        for payload in ("not json", "[1, 2]", "[true,0,0,0.8]",
                        '["0.2",0,0,0.8]', "[NaN,0,0,0.8]",
                        "[Infinity,0,0,0.8]", "[0,0,0,-1]"):
            with self.subTest(payload=payload):
                with self.assertRaises(ValueError):
                    receiver_module.decode_command(payload)
                self.message(payload)
        self.now += 0.51
        self.update()
        self.assertEqual(self.balance.command, (0, 0, 0, 0.8))

    def test_pause_discards_old_motion_and_requires_fresh_message(self):
        self.message("[0.2, 0, 0, 0.8]")
        self.update()
        self.playing = False
        self.update()
        self.assertEqual(self.balance.command, (0, 0, 0, 0.8))
        self.playing = True
        self.update()
        self.assertEqual(self.balance.command, (0, 0, 0, 0.8))

    def test_controller_replacement_closes_receiver_and_late_packets_are_ignored(self):
        self.message("[0.2, 0, 0, 0.8]")
        self.update()
        self.main.balance = object()
        self.update()
        self.subscriber.Close.assert_called_once()
        self.assertIsNone(self.receiver._update_subscription)
        self.assertEqual(self.balance.command, (0, 0, 0, 0.8))
        self.message("[0.5, 0, 0, 0.8]")
        self.assertIsNone(self.receiver._latest)

    def test_sender_mapping_and_release_round_trip(self):
        commands = sender_module.KeyboardCommands()
        for name in "wazc":
            commands.on_press(SimpleNamespace(char=name))
        self.assertEqual(commands.update(), [0.05, 0.05, 0.05, 0.75])
        self.message(json.dumps(commands.command()))
        self.update()
        self.assertEqual(self.balance.command, (0.05, 0.05, 0.05, 0.75))
        for name in "wazc":
            commands.on_release(SimpleNamespace(char=name))
        commands.update()
        self.message(json.dumps(commands.command()))
        self.update()
        self.assertEqual(self.balance.command, (0, 0, 0, 0.8))
        commands.on_press(SimpleNamespace(char="q"))
        self.assertTrue(commands.finished.is_set())


class KeyboardRampCheck(unittest.TestCase):
    def key(self, commands, name, pressed=True):
        handler = commands.on_press if pressed else commands.on_release
        handler(SimpleNamespace(char=name))

    def test_forward_ramp_and_faster_release(self):
        commands = sender_module.KeyboardCommands()
        self.key(commands, "w")
        samples = [commands.update()[0] for _ in range(20)]
        self.assertEqual(samples[:4], [0.05, 0.1, 0.15, 0.2])
        self.assertEqual(samples[7], 0.4)
        self.assertEqual(samples[-1], 1.0)
        self.assertEqual(commands.update()[0], 1.0)
        self.key(commands, "w", False)
        release = [commands.update()[0] for _ in range(10)]
        self.assertEqual(release, [0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1, 0.0])
        self.assertEqual(commands.update()[0], 0.0)

    def test_default_limits_crouch_and_return(self):
        commands = sender_module.KeyboardCommands()
        for name in "saxc":
            self.key(commands, name)
        for _ in range(40):
            commands.update()
        self.assertEqual(commands.command(), [-0.6, 0.5, -1.57, 0.3])
        for name in "saxc":
            self.key(commands, name, False)
        for _ in range(16):
            commands.update()
        self.assertEqual(commands.command(), [0, 0, 0, 0.8])

    def test_reversal_passes_through_zero_and_getters_do_not_ramp(self):
        commands = sender_module.KeyboardCommands()
        self.key(commands, "w")
        for _ in range(4):
            commands.update()
        self.assertEqual(commands.command()[0], 0.2)
        self.assertEqual(commands.command()[0], 0.2)
        self.key(commands, "w", False)
        self.key(commands, "s")
        self.assertEqual([commands.update()[0] for _ in range(5)],
                         [0.15, 0.1, 0.05, 0, -0.05])

    def test_configured_caps_do_not_change_ramp_increment(self):
        commands = sender_module.KeyboardCommands(
            forward_speed=0.4, sideways_speed=0.15,
            yaw_speed=0.3, backward_speed=0.2,
        )
        for name in "wdz":
            self.key(commands, name)
        self.assertEqual(commands.update(), [0.05, -0.05, 0.05, 0.8])
        for _ in range(20):
            commands.update()
        self.assertEqual(commands.command(), [0.4, -0.15, 0.3, 0.8])


if __name__ == "__main__":
    unittest.main()
