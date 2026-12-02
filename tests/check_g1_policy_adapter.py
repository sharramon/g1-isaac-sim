"""Offline verification with the real model; does not connect to the GUI.

Run with unitree_sim_env Python; see docs/WHOLEBODY_CONTROLLER.md.
"""

import ast
import json
import sys
import unittest
from pathlib import Path
from types import ModuleType, SimpleNamespace
from typing import Optional, Sequence
from unittest.mock import patch

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "Scripts"))
from g1_control import G1Controller, _rotate_into_body

UNITREE = Path("/home/code/unitree_sim_isaaclab")
BUFFERS = Path("/home/code/IsaacLab/source/isaaclab/isaaclab/utils/buffers")
NAMES = [item["name"] for item in json.loads(
    (ROOT / "Scripts/Joints/g1_dofs.json").read_text()
)["dofs"]]


def load_reference_class(path, class_name, namespace, methods=None):
    """Read method definitions without executing application imports/startup."""
    tree = ast.parse(path.read_text())
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == class_name)
    if methods is not None:
        node.body = [n for n in node.body if isinstance(n, ast.FunctionDef) and n.name in methods]
        node.bases = []
    module = ast.Module(body=[node], type_ignores=[])
    exec(compile(ast.fix_missing_locations(module), str(path), "exec"), namespace)
    return namespace[class_name]


class FakeRobot:
    def __init__(self, names=NAMES):
        self.dof_names = list(names)
        self.q = np.zeros((1, len(names)), dtype=np.float32)
        self.dq = self.q.copy()
        self.positions = np.array([[0, 0, 0.8]], dtype=np.float32)
        self.orientations = np.array([[1, 0, 0, 0]], dtype=np.float32)
        self.velocities = np.zeros((1, 6), dtype=np.float32)
        self.targets = None
        self.gains = None

    def is_physics_handle_valid(self): return True
    def get_joint_positions(self): return self.q.copy()
    def get_joint_velocities(self): return self.dq.copy()
    def get_dof_limits(self): return np.tile([-10.0, 10.0], (1, len(self.dof_names), 1))
    def get_world_poses(self): return self.positions.copy(), self.orientations.copy()
    def get_velocities(self): return self.velocities.copy()
    def set_joint_position_targets(self, value): self.targets = value.copy()


class PolicyAdapterCheck(unittest.TestCase):
    def setUp(self):
        self.units = 1.0
        omni, usd, pxr = ModuleType("omni"), ModuleType("omni.usd"), ModuleType("pxr")
        usd.get_context = lambda: SimpleNamespace(get_stage=lambda: object())
        omni.usd = usd
        pxr.UsdGeom = SimpleNamespace(
            GetStageUpAxis=lambda stage: "Z", Tokens=SimpleNamespace(z="Z"),
            GetStageMetersPerUnit=lambda stage: self.units,
        )
        pxr.UsdPhysics = SimpleNamespace(GetStageKilogramsPerUnit=lambda stage: 1.0)
        self.modules = patch.dict(sys.modules, {"omni": omni, "omni.usd": usd, "pxr": pxr})
        self.modules.start()
        self.addCleanup(self.modules.stop)

    def test_real_model_matches_unitree_observations_and_targets(self):
        robot = FakeRobot()
        adapter = G1Controller(robot)
        namespace = {"torch": torch, "Sequence": Sequence, "Optional": Optional, "ast": ast}
        circular = load_reference_class(BUFFERS / "circular_buffer.py", "CircularBuffer", namespace)
        delay = load_reference_class(BUFFERS / "delay_buffer.py", "DelayBuffer", namespace)
        reference_class = load_reference_class(
            UNITREE / "action_provider/action_provider_wh_dds.py", "DDSRLActionProvider", namespace,
            {"compute_current_observations", "compute_observations", "run_policy", "get_action"},
        )
        reference = reference_class()
        ref_robot = SimpleNamespace(data=SimpleNamespace())

        class Scene(dict):
            def write_data_to_sim(self): pass
            def update(self, dt): pass

        ref_robot.set_joint_position_target = lambda value: setattr(ref_robot, "targets", value.clone())
        reference.env = SimpleNamespace(
            device="cpu", physics_dt=0.005, scene=Scene(robot=ref_robot),
            sim=SimpleNamespace(step=lambda **kw: None, render=lambda: None),
            observation_manager=SimpleNamespace(compute=lambda: None),
        )
        reference.name = "offline reference"
        reference.action_to_indices = adapter.leg_indices.tolist()
        reference.waist_to_all_indices = adapter._indices([
            "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"
        ]).tolist()
        reference.all_obs_indices = adapter.observation_indices.tolist()
        reference.old_action_indices = adapter.body_indices.tolist()
        reference.default_action_positions = torch.tensor(adapter.reference_positions[None])
        reference.default_action_velocities = torch.zeros_like(reference.default_action_positions)
        reference.default_waist_positions = reference.default_action_positions[:, reference.waist_to_all_indices]
        reference.obs_scales = dict.fromkeys(["ang_vel", "projected_gravity", "commands", "joint_pos", "joint_vel", "actions"], 1.0)
        reference.actor_obs_buffer = circular(10, 1, "cpu")
        reference.action_buffer = delay(5, 1, "cpu")
        reference.action_buffer.compute(torch.zeros((1, 29)))
        reference.num_envs, reference.clip_obs = 1, 100
        reference.clip_actions, reference.action_scale = 100, 0.25
        reference._full_action_buf = torch.zeros(len(NAMES))
        reference._positions_buf = torch.empty(29)
        reference._arm_target_idx_t = torch.tensor(adapter.observation_indices[12:])
        reference._arm_source_idx_t = torch.arange(15, 29)
        sdk_positions = np.zeros(29, dtype=np.float32)
        sdk_positions[15:] = adapter.reference_positions[adapter.observation_indices[12:]]
        reference.robot_dds = SimpleNamespace(get_robot_command=lambda: {"motor_cmd": {"positions": sdk_positions}})
        reference.enable_robot = "g129"
        reference.gripper_dds = reference.dex3_dds = reference.inspire_dds = None
        reference.run_command_dds = SimpleNamespace(
            get_run_command=lambda: {"run_command": adapter.command.tolist()},
            write_run_command=lambda value: None,
        )
        reference.policy = lambda obs: torch.tensor(adapter.session.run(
            [adapter.output_name], {adapter.input_name: obs.numpy()}
        )[0])

        rng = np.random.default_rng(4)
        for cycle in range(15):
            robot.q[0] = adapter.reference_positions + rng.normal(0, 0.01, len(NAMES))
            robot.dq[0] = rng.normal(0, 0.02, len(NAMES))
            angle = 0.02 * cycle
            robot.orientations[0] = [np.cos(angle / 2), 0, np.sin(angle / 2), 0]
            robot.velocities[0, 3:] = rng.normal(0, 0.03, 3)
            adapter.set_command(forward=0.1 if cycle > 3 else 0, yaw_rate=0.01 * cycle)
            ref_robot.data.root_ang_vel_b = torch.tensor(_rotate_into_body(robot.orientations[0], robot.velocities[0, 3:])[None])
            ref_robot.data.projected_gravity_b = torch.tensor(_rotate_into_body(robot.orientations[0], np.array([0, 0, -1], dtype=np.float32))[None])
            ref_robot.data.joint_pos = torch.tensor(robot.q)
            ref_robot.data.joint_vel = torch.tensor(robot.dq)
            reference.get_action(reference.env)
            targets = adapter.compute_targets()
            np.testing.assert_allclose(adapter.last_observation, reference.actor_obs_buffer.buffer.reshape(1, -1).numpy(), atol=1e-6)
            np.testing.assert_allclose(targets, ref_robot.targets.numpy(), atol=1e-6)
            self.assertIsNone(robot.targets, "compute_targets must not actuate the fake robot")

    def test_permuted_scene_order_preserves_joint_targets(self):
        first = FakeRobot()
        second = FakeRobot(list(reversed(NAMES)))
        a, b = G1Controller(first), G1Controller(second)
        first.q[0], second.q[0] = a.reference_positions, b.reference_positions
        for _ in range(3):
            qa, qb = a.compute_targets(), b.compute_targets()
            np.testing.assert_allclose(qa, qb[::-1], atol=1e-6)

    def test_invalid_timestep_is_rejected_before_actuation(self):
        robot = FakeRobot()
        controller = G1Controller(robot)
        with self.assertRaisesRegex(ValueError, "0.005"):
            controller.update(1 / 60)
        self.assertIsNone(robot.targets)

    def test_world_to_body_quaternion_rotation(self):
        q = np.array([np.cos(np.pi / 4), 0, 0, np.sin(np.pi / 4)])
        np.testing.assert_allclose(_rotate_into_body(q, np.array([1, 0, 0])), [0, -1, 0], atol=1e-6)


if __name__ == "__main__":
    unittest.main(verbosity=2)
