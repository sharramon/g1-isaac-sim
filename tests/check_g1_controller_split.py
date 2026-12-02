"""Offline checks for reset, policy inference, and the balance-loop lifecycle."""

from contextlib import contextmanager
import importlib
import json
import sys
import unittest
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "Scripts"))
JOINTS = ROOT / "Scripts" / "Joints"
RESET_POSE = json.loads((JOINTS / "g1_reset_pose.json").read_text())
NAMES = list(RESET_POSE["joint_positions_rad"])


class FakeRobot:
    def __init__(self, names):
        self.dof_names = list(names)
        self.q = np.zeros((1, len(names)), dtype=np.float32)
        self.dq = np.ones_like(self.q)
        self.positions = np.zeros((1, 3), dtype=np.float32)
        self.orientations = np.array([[1, 0, 0, 0]], dtype=np.float32)
        self.velocities = np.ones((1, 6), dtype=np.float32)
        self.targets = None
        self.target_calls = 0

    def is_physics_handle_valid(self):
        return True

    def get_dof_limits(self):
        return np.tile([-3.14, 3.14], (1, len(self.dof_names), 1))

    def get_joint_positions(self):
        return self.q

    def get_joint_velocities(self):
        return self.dq

    def get_world_poses(self):
        return self.positions, self.orientations

    def get_velocities(self):
        return self.velocities

    def set_world_poses(self, positions, orientations):
        self.positions = positions.copy()
        self.orientations = orientations.copy()

    def set_velocities(self, velocities):
        self.velocities = velocities.copy()

    def set_joint_positions(self, positions):
        self.q = positions.copy()

    def set_joint_velocities(self, velocities):
        self.dq = velocities.copy()

    def set_joint_position_targets(self, positions):
        self.targets = positions.copy()
        self.target_calls += 1

    def set_joint_velocity_targets(self, velocities):
        self.velocity_targets = velocities.copy()

    def set_gains(self, kps, kds):
        self.kps, self.kds = kps.copy(), kds.copy()

    def set_max_efforts(self, efforts):
        self.max_efforts = efforts.copy()

    def set_max_joint_velocities(self, velocities):
        self.max_velocities = velocities.copy()

    def set_armatures(self, armatures):
        self.armatures = armatures.copy()

    def set_enabled_self_collisions(self, enabled):
        self.self_collisions = enabled.copy()

    def set_solver_position_iteration_counts(self, counts):
        self.position_iterations = counts.copy()

    def set_solver_velocity_iteration_counts(self, counts):
        self.velocity_iterations = counts.copy()


class ControllerSplitCheck(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Only the simulator interfaces are replaced. NumPy and ONNX Runtime
        # are the real packages from unitree_sim_env.
        carb = ModuleType("carb")
        carb.log_info = lambda message: None
        carb.log_warn = lambda message: None
        carb.log_error = lambda message: None
        omni, usd, pxr = (
            ModuleType("omni"), ModuleType("omni.usd"), ModuleType("pxr")
        )
        omni.usd = usd
        usd.get_context = lambda: SimpleNamespace(get_stage=lambda: object())
        pxr.UsdGeom = SimpleNamespace(
            GetStageMetersPerUnit=lambda stage: 0.01,
            GetStageUpAxis=lambda stage: "Z", Tokens=SimpleNamespace(z="Z"),
        )
        pxr.UsdPhysics = SimpleNamespace(
            GetStageKilogramsPerUnit=lambda stage: 0.5
        )
        cls.modules = patch.dict(sys.modules, {
            "carb": carb, "omni": omni, "omni.usd": usd, "pxr": pxr,
        })
        cls.modules.start()
        cls.addClassCleanup(cls.modules.stop)
        cls.control = importlib.import_module("Control.g1_control")
        cls.policy = importlib.import_module("Control.g1_policy")
        cls.balance = importlib.import_module("Control.g1_balance")
        cls.check_joints = staticmethod(
            importlib.import_module("Joints.joint_check").check_joints
        )

    def make_objects(self, names=NAMES):
        robot = FakeRobot(names)
        controller = self.control.G1Controller(robot)
        policy = self.policy.G1Policy(names, self.check_joints(names))
        balance = self.balance.G1Balance(controller, policy)
        return robot, controller, policy, balance

    @contextmanager
    def fake_runtime(self):
        """Exercise real callback registration/cleanup code without Isaac Sim."""
        timeline = SimpleNamespace(playing=True, paused=False)
        timeline.is_playing = lambda: timeline.playing

        def pause():
            timeline.playing = False
            timeline.paused = True

        timeline.pause = pause
        manager = SimpleNamespace(callbacks={}, next_id=0, dt=0.005)
        manager.get_physics_dt = lambda: manager.dt

        def register(callback, event, name):
            manager.next_id += 1
            manager.callbacks[manager.next_id] = (callback, event)
            return manager.next_id

        manager.register_callback = register
        manager.deregister_callback = lambda key: manager.callbacks.pop(key)
        events = SimpleNamespace(PRE_PHYSICS_STEP="pre", TIMELINE_STOP="stop")
        simulation_manager = ModuleType("isaacsim.core.simulation_manager")
        simulation_manager.SimulationManager = manager
        simulation_manager.IsaacEvents = events
        timeline_module = ModuleType("omni.timeline")
        timeline_module.get_timeline_interface = lambda: timeline
        stream = SimpleNamespace(
            create_subscription_to_pop=lambda callback: SimpleNamespace(callback=callback)
        )
        context = SimpleNamespace(get_stage_event_stream=lambda: stream)
        runtime = SimpleNamespace(manager=manager, events=events, timeline=timeline)
        with (
            patch.dict(sys.modules, {
                "omni.timeline": timeline_module,
                "isaacsim.core.simulation_manager": simulation_manager,
            }),
            patch.object(self.control.omni, "timeline", timeline_module, create=True),
            patch.object(self.control.omni.usd, "get_context", lambda: context),
            patch.object(
                self.control.omni.usd, "StageEventType",
                SimpleNamespace(CLOSING=1, OPENED=2), create=True,
            ),
        ):
            yield runtime

    def load_fixed_actions(self, policy, actions=None):
        if actions is None:
            actions = np.ones((1, 12), dtype=np.float32)
        policy.policy = SimpleNamespace(run=Mock(return_value=[actions]))
        policy.input_name, policy.output_name = "obs", "actions"

    def test_reset_restores_recording_without_changing_policy_reference(self):
        robot, controller, policy, balance = self.make_objects()
        reference_before = policy.reference_positions.copy()
        balance.reset_and_hold()

        recorded = np.array([[
            RESET_POSE["joint_positions_rad"][name] for name in NAMES
        ]], dtype=np.float32)
        np.testing.assert_array_equal(robot.q, recorded)
        np.testing.assert_array_equal(robot.targets, recorded)
        np.testing.assert_array_equal(controller.reset_positions, recorded)
        np.testing.assert_array_equal(
            robot.positions, np.array(
                [RESET_POSE["root_world_position"]], dtype=np.float32
            )
        )
        np.testing.assert_array_equal(
            robot.orientations, np.array(
                [RESET_POSE["root_world_orientation_wxyz"]], dtype=np.float32
            )
        )
        np.testing.assert_array_equal(robot.dq, np.zeros_like(recorded))
        np.testing.assert_array_equal(robot.velocities, np.zeros((1, 6)))
        np.testing.assert_array_equal(
            robot.velocity_targets, np.zeros_like(recorded)
        )
        np.testing.assert_array_equal(policy.reference_positions, reference_before)
        self.assertFalse(np.shares_memory(
            controller.reset_positions, policy.reference_positions
        ))
        index = NAMES.index("left_knee_joint")
        self.assertAlmostEqual(float(policy.reference_positions[index]), 0.42)

    def test_joint_order_does_not_change_reset_or_policy_meaning(self):
        first = self.make_objects()
        second = self.make_objects(list(reversed(NAMES)))
        first[3].reset_and_hold()
        second[3].reset_and_hold()
        np.testing.assert_array_equal(first[0].q, second[0].q[:, ::-1])
        np.testing.assert_array_equal(
            first[2].reference_positions, second[2].reference_positions[::-1]
        )
        np.testing.assert_array_equal(
            first[2].reference_positions[first[2].observation_indices],
            second[2].reference_positions[second[2].observation_indices],
        )

    def test_motor_settings_retain_stage_unit_conversion(self):
        robot, controller, _, _ = self.make_objects()
        controller.configure_drives()
        hip = NAMES.index("left_hip_pitch_joint")
        scale = 1.0 / (0.5 * 0.01**2)
        self.assertAlmostEqual(float(robot.kps[0, hip]), 200.0 * scale)
        self.assertAlmostEqual(float(robot.kds[0, hip]), 5.0 * scale)
        self.assertAlmostEqual(float(robot.max_efforts[0, hip]), 88.0 * scale)
        self.assertAlmostEqual(float(robot.armatures[0, hip]), 0.01 * scale)
        self.assertAlmostEqual(float(robot.max_velocities[0, hip]), 32.0)

    def test_state_snapshot_is_independent_of_robot_buffers(self):
        robot, controller, _, _ = self.make_objects()
        robot.q[0, 0] = 0.2
        robot.velocities[0, 3:] = [1, 2, 3]
        state = controller.read_state()
        self.assertEqual(state["joint_positions"].shape, (53,))
        np.testing.assert_array_equal(
            state["root_angular_velocity_world"], [1, 2, 3]
        )
        for value in state.values():
            value[:] = 99
        self.assertAlmostEqual(float(robot.q[0, 0]), 0.2)
        np.testing.assert_array_equal(robot.velocities[0, 3:], [1, 2, 3])

    def test_movement_command_does_not_change_recorded_height(self):
        robot, _, _, balance = self.make_objects()
        balance.set_command(forward=0.1, height=0.7)
        balance.reset_and_hold()
        np.testing.assert_allclose(balance.command, [0.1, 0, 0, 0.7])
        self.assertAlmostEqual(
            float(robot.positions[0, 2]),
            RESET_POSE["root_world_position"][2], places=5,
        )
        with self.assertRaises(ValueError):
            balance.set_command(forward=float("nan"))

    def test_real_onnx_model_still_loads_in_policy(self):
        _, _, policy, _ = self.make_objects()
        policy.load_policy(
            "/home/code/unitree_sim_isaaclab/assets/model/policy.onnx"
        )
        self.assertEqual(policy.policy.get_inputs()[0].shape, [1, 910])
        self.assertEqual(policy.policy.get_outputs()[0].shape, [1, 12])

    def test_real_policy_matches_existing_unitree_adapter_over_multiple_cycles(self):
        # The original adapter has a separate parity check against Unitree's
        # actual provider. Comparing real inputs AND outputs here catches layout,
        # action-history, ordering, scaling, and quaternion regressions together.
        legacy = importlib.import_module("g1_control")
        robot, controller, policy, balance = self.make_objects()
        policy.load_policy(
            "/home/code/unitree_sim_isaaclab/assets/model/policy.onnx"
        )
        reference = legacy.G1Controller(robot)
        rng = np.random.default_rng(14)
        for index in range(15):
            robot.q[0] = policy.reference_positions + rng.normal(0, 0.02, len(NAMES))
            robot.dq[0] = rng.normal(0, 0.03, len(NAMES))
            angle = index * 0.03
            robot.orientations[0] = [np.cos(angle / 2), 0, np.sin(angle / 2), 0]
            robot.velocities[0, 3:] = rng.normal(0, 0.05, 3)
            balance.set_command(forward=index * 0.01, yaw_rate=-index * 0.01)
            reference.set_command(forward=index * 0.01, yaw_rate=-index * 0.01)
            targets = policy.compute_targets(controller.read_state(), balance.command)
            expected = reference.compute_targets()
            np.testing.assert_allclose(targets[0], expected, atol=1e-6)
            np.testing.assert_allclose(
                policy.last_observation, reference.last_observation, atol=1e-6
            )
        self.assertIsNone(robot.targets, "Policy inference must not actuate the robot")

    def test_observation_rotation_history_and_reset(self):
        robot, controller, policy, balance = self.make_objects()
        self.load_fixed_actions(policy)
        robot.q[0] = policy.reference_positions
        robot.dq[:] = 0
        robot.velocities[:] = 0
        state = controller.read_state()
        frame = policy.build_observation(state, balance.command)
        np.testing.assert_array_equal(frame[:6], [0, 0, 0, 0, 0, -1])
        np.testing.assert_array_equal(frame[10:], np.zeros(81))

        for index in range(12):
            balance.set_command(forward=0.01 * index)
            policy.compute_targets(state, balance.command)
        np.testing.assert_allclose(
            policy.last_observation.reshape(10, 91)[:, 6],
            np.arange(2, 12) * 0.01, atol=1e-6,
        )
        policy.reset_history()
        policy.compute_targets(state, balance.command)
        history = policy.last_observation.reshape(10, 91)
        np.testing.assert_array_equal(history, np.tile(history[0], (10, 1)))
        np.testing.assert_array_equal(history[:, -29:], np.zeros((10, 29)))

        rotated = self.policy.rotate_into_body(
            [np.sqrt(0.5), 0, 0, np.sqrt(0.5)], [1, 0, 0]
        )
        np.testing.assert_allclose(rotated, [0, -1, 0], atol=1e-6)

    def test_policy_targets_remain_correct_with_reversed_scene_order(self):
        first = self.make_objects()
        second = self.make_objects(list(reversed(NAMES)))
        for robot, controller, policy, balance in (first, second):
            self.load_fixed_actions(policy, np.arange(12, dtype=np.float32)[None])
            robot.q[0] = policy.reference_positions
            robot.dq[:] = 0
        for _ in range(3):
            arm_targets = np.linspace(-0.2, 0.3, 14, dtype=np.float32)
            a = first[2].compute_targets(
                first[1].read_state(), first[3].command, arm_targets=arm_targets
            )
            b = second[2].compute_targets(
                second[1].read_state(), second[3].command, arm_targets=arm_targets
            )
            np.testing.assert_array_equal(a, b[:, ::-1])

    def test_balance_infers_every_four_steps_and_stop_removes_callbacks(self):
        robot, controller, policy, balance = self.make_objects()
        self.load_fixed_actions(policy)
        reset_before = json.loads((JOINTS / "g1_reset_pose.json").read_text())
        with self.fake_runtime() as runtime:
            balance.start()
            self.assertEqual(len(runtime.manager.callbacks), 2)
            balance.start()
            self.assertEqual(len(runtime.manager.callbacks), 2)
            standing = policy.reference_positions.copy()
            standing[policy.arm_indices] = [
                RESET_POSE["joint_positions_rad"][policy.joint_names[index]]
                for index in policy.arm_indices
            ]
            np.testing.assert_array_equal(robot.q[0], standing)
            self.assertEqual(
                reset_before, json.loads((JOINTS / "g1_reset_pose.json").read_text())
            )
            for _ in range(9):
                balance._on_physics_step(0.005)
            self.assertEqual(policy.policy.run.call_count, 3)
            expected = standing.copy()
            expected[policy.leg_indices] += 0.25
            np.testing.assert_allclose(robot.targets[0], expected, atol=1e-6)
            balance.stop()
            self.assertFalse(runtime.manager.callbacks)
            self.assertIsNone(balance._stage_subscription)
            calls = robot.target_calls
            balance._on_physics_step(0.005)
            self.assertEqual(robot.target_calls, calls)

    def test_user_arm_pose_survives_startup_and_leg_inference(self):
        robot, controller, policy, balance = self.make_objects()
        self.load_fixed_actions(policy)
        references = policy.reference_positions.copy()
        desired_arms = np.linspace(-0.3, 0.5, 14, dtype=np.float32)
        original_reset = controller.reset_pose

        def restore_custom_recording():
            original_reset()
            # Simulate a recording with distinct user-chosen arm angles without
            # changing the user's actual JSON file on disk.
            controller.reset_positions[0, policy.arm_indices] = desired_arms

        with (
            self.fake_runtime(),
            patch.object(controller, "reset_pose", side_effect=restore_custom_recording),
        ):
            balance.start()
            np.testing.assert_array_equal(robot.q[0, policy.arm_indices], desired_arms)
            np.testing.assert_array_equal(robot.q[0, policy.leg_indices], references[policy.leg_indices])
            for _ in range(9):
                balance._on_physics_step(0.005)
                np.testing.assert_array_equal(
                    robot.targets[0, policy.arm_indices], desired_arms
                )
            np.testing.assert_array_equal(policy.reference_positions, references)
            np.testing.assert_allclose(
                robot.targets[0, policy.leg_indices],
                references[policy.leg_indices] + 0.25,
            )
            frame = policy.build_observation(controller.read_state(), balance.command)
            np.testing.assert_allclose(
                frame[22:36], desired_arms - references[policy.arm_indices]
            )
            arm_action_slots = [
                policy.body_indices.tolist().index(int(index))
                for index in policy.arm_indices
            ]
            np.testing.assert_array_equal(
                policy.previous_body_action[arm_action_slots], desired_arms
            )
            balance.stop()

    def test_invalid_arm_targets_are_rejected_before_inference(self):
        _, controller, policy, balance = self.make_objects()
        self.load_fixed_actions(policy)
        for invalid in (np.zeros(13), np.full(14, np.nan)):
            with self.assertRaisesRegex(ValueError, "14 finite arm"):
                policy.compute_targets(
                    controller.read_state(), balance.command, arm_targets=invalid
                )
        policy.policy.run.assert_not_called()
        self.assertFalse(policy.history)

    def test_invalid_timestep_is_rejected_before_initial_pose_or_inference(self):
        robot, _, policy, balance = self.make_objects()
        self.load_fixed_actions(policy)
        with self.fake_runtime() as runtime:
            runtime.manager.dt = 1 / 60
            with self.assertRaisesRegex(ValueError, "0.005"):
                balance.start()
            self.assertIsNone(robot.targets)
            self.assertFalse(runtime.manager.callbacks)
            policy.policy.run.assert_not_called()

    def test_expired_articulation_is_rejected_before_startup(self):
        robot, _, policy, balance = self.make_objects()
        self.load_fixed_actions(policy)
        robot.is_physics_handle_valid = lambda: False
        with self.fake_runtime() as runtime:
            with self.assertRaisesRegex(RuntimeError, "fresh articulation"):
                balance.start()
            self.assertIsNone(robot.targets)
            self.assertFalse(runtime.manager.callbacks)

    def test_invalid_actions_pause_physics_and_detach_loop(self):
        robot, _, policy, balance = self.make_objects()
        self.load_fixed_actions(policy, np.full((1, 12), np.nan, dtype=np.float32))
        with self.fake_runtime() as runtime:
            balance.start()
            calls = robot.target_calls
            balance._on_physics_step(0.005)
            self.assertFalse(balance.running)
            self.assertTrue(runtime.timeline.paused)
            self.assertFalse(runtime.manager.callbacks)
            self.assertEqual(robot.target_calls, calls)
            self.assertIn("finite leg actions", balance.last_error)

    def test_new_loop_replaces_old_loop_and_stage_or_timeline_stop_detaches(self):
        first, second = self.make_objects(), self.make_objects()
        self.load_fixed_actions(first[2])
        self.load_fixed_actions(second[2])
        with self.fake_runtime() as runtime:
            first[3].start()
            second[3].start()
            self.assertFalse(first[3].running)
            self.assertTrue(second[3].running)
            self.assertEqual(len(runtime.manager.callbacks), 2)
            second[3]._on_timeline_stop(None)
            self.assertFalse(runtime.manager.callbacks)
            second[3].start()
            second[3]._on_stage_event(SimpleNamespace(type=1))
            self.assertFalse(second[3].running)
            self.assertFalse(runtime.manager.callbacks)

    def test_centimetre_recording_resets_at_same_physical_height_in_metres(self):
        with patch.object(self.control.UsdGeom, "GetStageMetersPerUnit", return_value=1.0):
            robot, controller, _, _ = self.make_objects()
        controller.reset_pose(restore_root=True)
        expected = np.asarray(RESET_POSE["root_world_position"]) * 0.01
        np.testing.assert_allclose(robot.positions[0], expected, atol=1e-7)
        self.assertAlmostEqual(float(robot.positions[0, 2]), 0.8, places=6)
        np.testing.assert_array_equal(
            robot.q[0],
            np.asarray([RESET_POSE["joint_positions_rad"][name] for name in NAMES],
                       dtype=np.float32),
        )

    def test_startup_preserves_scene_root_position_and_orientation(self):
        for stage_units in (0.01, 1.0):
            with self.subTest(stage_units=stage_units):
                with patch.object(self.control.UsdGeom, "GetStageMetersPerUnit", return_value=stage_units):
                    robot, controller, policy, balance = self.make_objects()
                self.load_fixed_actions(policy)
                robot.positions[:] = [[12.0, -4.0, 0.85]]
                robot.orientations[:] = [[0.70710677, 0, 0, 0.70710677]]
                position = robot.positions.copy()
                orientation = robot.orientations.copy()
                with (
                    self.fake_runtime(),
                    patch.object(robot, "set_world_poses", wraps=robot.set_world_poses) as set_root,
                ):
                    balance.start()
                    balance.stop()
                    # The saved startup restarts balance after handling inertia.
                    balance.start()
                    set_root.assert_not_called()
                    np.testing.assert_array_equal(robot.positions, position)
                    np.testing.assert_array_equal(robot.orientations, orientation)
                    np.testing.assert_array_equal(robot.q[0], policy.reference_positions)
                    balance.stop()

    def test_policy_targets_pass_through_without_clipping_to_joint_limits(self):
        robot, controller, _, _ = self.make_objects()
        controller.set_joint_targets(np.full_like(robot.q, 10.0))
        np.testing.assert_array_equal(robot.targets, np.full_like(robot.q, 10.0))
        with self.assertRaises(ValueError):
            controller.set_joint_targets(np.full_like(robot.q, np.nan))


if __name__ == "__main__":
    unittest.main(verbosity=2)
