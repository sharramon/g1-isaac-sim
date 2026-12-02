"""Turn robot measurements into joint targets using Unitree's ONNX policy.

Observation/action layout follows Unitree's action_provider_wh_dds.py
(Unitree Robotics, Apache-2.0). This module receives measurements as data and
returns targets; it never moves the robot or advances simulation itself.
"""

from collections import deque

import carb
import numpy as np
import onnxruntime as ort

from Control.joint_settings import joint_setting, load_joint_settings


def rotate_into_body(quaternion, vector):
    """Express a world vector in the pelvis frame using a w,x,y,z quaternion."""
    quaternion = np.asarray(quaternion, dtype=np.float32)
    vector = np.asarray(vector, dtype=np.float32)
    if quaternion.shape != (4,) or vector.shape != (3,):
        raise ValueError("Expected a quaternion of length 4 and vector of length 3")
    norm = np.linalg.norm(quaternion)
    if not np.isfinite(norm) or norm < 1e-8:
        raise ValueError("Invalid pelvis quaternion")

    # Inverting a unit quaternion negates its imaginary (x,y,z) components.
    w, x, y, z = quaternion / norm
    inverse_xyz = np.array([-x, -y, -z], dtype=np.float32)
    cross = 2.0 * np.cross(inverse_xyz, vector)
    return vector + w * cross + np.cross(inverse_xyz, cross)


class G1Policy:
    """Keep model-specific data separate from the robot's recorded reset pose."""

    def __init__(self, joint_names, joint_mapping):
        # Simulator joint order differs from the order of the model's inputs and
        # outputs. These indices select each group in the required policy order.
        self.joint_names = tuple(joint_names)
        if joint_mapping["scene_indices"] != {
            name: index for index, name in enumerate(self.joint_names)
        }:
            raise ValueError("Joint mapping does not match this robot's joint order")
        self.settings = load_joint_settings()

        # The previous-action input covers 29 body joints; model outputs cover
        # only 12 leg joints. Fingers are not among those 12 outputs.
        self.body_indices = np.array(
            joint_mapping["body_indices"], dtype=np.int64
        )
        self.leg_indices = np.array(
            joint_mapping["leg_output_indices"], dtype=np.int64
        )
        scene_indices = joint_mapping["scene_indices"]
        self.arm_indices = np.array([
            scene_indices[name]
            for name in self.settings["arm_observation_joints"]
        ], dtype=np.int64)
        # Joint observations contain the 12 legs followed by the 14 arm joints.
        self.observation_indices = np.concatenate((
            self.leg_indices,
            self.arm_indices,
        ))
        if (
            len(self.body_indices) != 29
            or len(self.leg_indices) != 12
            or len(self.arm_indices) != 14
        ):
            raise ValueError("Expected 29 body joints, 12 legs, and 14 arm joints")
        self.load_reference_positions()
        self.policy = None
        self.reset_history()

    def load_reference_positions(self):
        """Read reference angles in radians, arranged in simulator joint order."""
        # These model reference angles are independent of the recorded reset.
        self.reference_positions = np.array([
            joint_setting(
                self.settings["reference_joint_positions"],
                name,
                default=0.0,
            )
            for name in self.joint_names
        ], dtype=np.float32)

    def load_policy(self, model_path):
        """Load and validate the model's float32 observation/action interface."""
        session = ort.InferenceSession(
            model_path,
            providers=["CPUExecutionProvider"],
        )

        # Metadata describes the interface: [1, 910] observations in, [1, 12]
        # leg corrections out. These calls do not evaluate the policy.
        inputs, outputs = session.get_inputs(), session.get_outputs()
        if (
            len(inputs) != 1
            or inputs[0].shape != [1, 910]
            or inputs[0].type != "tensor(float)"
            or len(outputs) != 1
            or outputs[0].shape != [1, 12]
            or outputs[0].type != "tensor(float)"
        ):
            raise ValueError("Expected float32 ONNX input [1, 910] and output [1, 12]")

        self.policy = session
        policy_input, policy_output = inputs[0], outputs[0]

        self.input_name = policy_input.name
        self.output_name = policy_output.name

        carb.log_info(
            f"Policy input: {self.input_name}, "
            f"shape={policy_input.shape}"
        )
        carb.log_info(
            f"Policy output: {self.output_name}, "
            f"shape={policy_output.shape}"
        )
        self.reset_history()

    def reset_history(self):
        """Forget the previous run before starting another standing attempt."""
        self.history = deque(maxlen=self.settings["history_length"])
        self.previous_body_action = np.zeros(29, dtype=np.float32)
        self.last_observation = None
        self.last_actions = None

    def build_observation(self, state, command):
        """Build one 91-value frame in the exact order used by this policy."""
        q = np.asarray(state["joint_positions"], dtype=np.float32)
        dq = np.asarray(state["joint_velocities"], dtype=np.float32)
        command = np.asarray(command, dtype=np.float32)
        expected = (len(self.joint_names),)
        if q.shape != expected or dq.shape != expected or command.shape != (4,):
            raise ValueError("Joint measurements or movement command have wrong shapes")

        orientation = state["root_orientation_wxyz"]
        # The model needs rotation and gravity relative to the robot, not to
        # the world. Gravity here is a unit direction, not 9.81 m/s squared.
        angular_velocity = rotate_into_body(
            orientation, state["root_angular_velocity_world"]
        )
        gravity = rotate_into_body(orientation, [0.0, 0.0, -1.0])
        observation = np.concatenate((
            angular_velocity,                         # 3
            gravity,                                  # 3
            command,                                  # 4
            (q - self.reference_positions)[self.observation_indices],  # 26
            dq[self.observation_indices],             # 26
            self.previous_body_action,                 # 29
        )).astype(np.float32)
        if observation.shape != (91,) or not np.isfinite(observation).all():
            raise ValueError("Expected 91 finite observation values")
        return observation

    def compute_targets(self, state, command, arm_targets=None):
        """Return joint targets, combining learned legs with requested arms.

        arm_targets contains 14 absolute joint angles in the configured arm
        order. These targets do not replace the model's reference angles used
        to calculate observations. Omitting them keeps the reference arm pose.
        """
        if self.policy is None:
            raise RuntimeError("Load the ONNX model before computing targets")

        base_targets = self.reference_positions.copy()
        if arm_targets is not None:
            arm_targets = np.asarray(arm_targets, dtype=np.float32)
            if arm_targets.shape != (14,) or not np.isfinite(arm_targets).all():
                raise ValueError("Expected 14 finite arm target angles")
            base_targets[self.arm_indices] = arm_targets
        observation = self.build_observation(state, command)

        # Match Isaac Lab's history: repeat the first frame into every slot,
        # then keep the ten most recent frames in oldest-to-newest order.
        if not self.history:
            self.history.extend(
                observation.copy() for _ in range(self.settings["history_length"])
            )
        else:
            self.history.append(observation)
        history = np.stack(self.history).reshape(1, -1)
        history = np.clip(
            history, -self.settings["observation_clip"],
            self.settings["observation_clip"],
        )
        if history.shape != (1, 910):
            raise ValueError("Policy history must contain ten 91-value frames")

        actions = np.asarray(self.policy.run(
            [self.output_name], {self.input_name: history}
        )[0], dtype=np.float32)
        if actions.shape != (1, 12) or not np.isfinite(actions).all():
            raise ValueError("Expected 12 finite leg actions from the policy")
        actions = actions[0]

        # The next observation uses raw leg actions, but absolute requested
        # targets for waist/arms. This mixed representation matches Unitree's
        # provider; storing the final scaled leg angles here would be wrong.
        previous_targets = base_targets.copy()
        previous_targets[self.leg_indices] = actions
        self.previous_body_action = previous_targets[self.body_indices].copy()

        # Only legs receive learned corrections. Arms keep their requested pose;
        # waist and fingers keep reference targets. The robot interface enforces
        # joint limits before sending the combined targets to the simulator.
        targets = base_targets
        targets[self.leg_indices] += self.settings["action_scale"] * np.clip(
            actions, -self.settings["action_clip"], self.settings["action_clip"]
        )
        self.last_observation = history.copy()
        self.last_actions = actions.copy()
        return targets[None, :]
