"""Run Unitree's G1 Wholebody ONNX policy on an existing scene articulation.

Adapted from unitree_sim_isaaclab/action_provider/action_provider_wh_dds.py
(Unitree Robotics, Apache-2.0). Pose and drive settings are recorded alongside
the joint-name JSON in Joints/wholebody_policy_settings.json.

This module does not launch Isaac Sim or advance physics. The GUI owns physics;
start() subscribes to its steps. See docs/WHOLEBODY_CONTROLLER.md for startup.
"""

import json
import re
from collections import deque
from pathlib import Path

import numpy as np
import onnxruntime as ort


_JOINTS = Path(__file__).with_name("Joints")
DEFAULT_MODEL = "/home/code/unitree_sim_isaaclab/assets/model/policy.onnx"
_active_controller = None


def _load_json(path):
    with Path(path).open(encoding="utf-8") as file:
        return json.load(file)


def _numpy(value):
    if hasattr(value, "detach"):
        value = value.detach().cpu().numpy()
    return np.asarray(value, dtype=np.float32)


def _rotate_into_body(quaternion, vector):
    """Inverse rotation for an Isaac Sim scalar-first (w,x,y,z) quaternion."""
    quaternion = _numpy(quaternion)
    norm = np.linalg.norm(quaternion)
    if not np.isfinite(norm) or norm < 1e-8:
        raise ValueError("Invalid pelvis quaternion")
    w, x, y, z = quaternion / norm
    inverse_xyz = np.array([-x, -y, -z], dtype=np.float32)
    cross = 2.0 * np.cross(inverse_xyz, vector)
    return vector + w * cross + np.cross(inverse_xyz, cross)


def configure_policy_physics():
    """Call once with the timeline STOPPED, before initializing g1_view.

    Configure the existing PhysicsScene for Unitree's 200 Hz physics. Creates a
    PhysicsScene if the stage has none. Values are authored in the open stage.
    """
    import omni.timeline
    import omni.usd
    from pxr import PhysxSchema, UsdGeom, UsdPhysics

    if not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Stop the timeline before configuring policy physics")
    stage = omni.usd.get_context().get_stage()
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        raise ValueError("The G1 policy requires a Z-up scene")
    scenes = [prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
    if len(scenes) > 1:
        raise ValueError("Select a single PhysicsScene before using this controller")
    scene = (UsdPhysics.Scene(scenes[0]) if scenes
             else UsdPhysics.Scene.Define(stage, "/World/PhysicsScene"))
    dt = _load_json(_JOINTS / "wholebody_policy_settings.json")["physics_dt"]
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr().Set(round(1 / dt))
    scene.CreateGravityDirectionAttr().Set((0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(9.81 / UsdGeom.GetStageMetersPerUnit(stage))


class G1Controller:
    """One simulated G1 with 29 body joints and Inspire hands.

    Construction validates the initialized articulation and loads the model.
    reset_to_stand() explicitly restores a starting pose in simulation.
    start()/stop() manage callbacks; update() can also be called by your own
    physics loop, but do not use both scheduling methods at once.
    """

    def __init__(self, articulation, joint_mapping=None, model_path=DEFAULT_MODEL):
        import omni.usd
        from pxr import UsdGeom, UsdPhysics

        self.robot = articulation
        if not self.robot.is_physics_handle_valid():
            raise RuntimeError("Initialize g1_view while physics is running first")
        self.names = list(self.robot.dof_names)
        self.scene_indices = {name: index for index, name in enumerate(self.names)}
        if len(self.names) != len(self.scene_indices):
            raise ValueError("Duplicate scene joint names")
        self.settings = _load_json(_JOINTS / "wholebody_policy_settings.json")
        expected = _load_json(_JOINTS / "wholebody_policy_joints.json")
        self.body_indices = self._indices(expected["body_joints"])
        self.leg_indices = self._indices(expected["leg_output_joints"])
        arm_indices = self._indices(self.settings["arm_observation_joints"])
        self.observation_indices = np.concatenate((self.leg_indices, arm_indices))
        if (len(self.body_indices), len(self.leg_indices), len(arm_indices)) != (29, 12, 14):
            raise ValueError("Expected 29 body joints, 12 leg outputs and 14 arm observations")
        if joint_mapping is not None:
            for key, actual in (("body_indices", self.body_indices),
                                ("leg_output_indices", self.leg_indices)):
                if list(joint_mapping[key]) != actual.tolist():
                    raise ValueError(f"Stale joint mapping: {key}; run check_joints again")

        self._template = self.robot.get_joint_positions()
        if _numpy(self._template).shape != (1, len(self.names)):
            raise ValueError("G1Controller expects exactly one articulation")
        self.stage = omni.usd.get_context().get_stage()
        if UsdGeom.GetStageUpAxis(self.stage) != UsdGeom.Tokens.z:
            raise ValueError("The G1 policy requires a Z-up scene")
        self.meters_per_unit = UsdGeom.GetStageMetersPerUnit(self.stage)
        kg_per_unit = UsdPhysics.GetStageKilogramsPerUnit(self.stage)
        # Angular drives use torque and inertia: kg * distance**2. Convert SI
        # settings to the stage's units (e.g. centimetres in an authored USD).
        self._torque_scale = 1.0 / (kg_per_unit * self.meters_per_unit**2)

        self.reference_positions = np.array([
            self._setting_for_joint(self.settings["reference_joint_positions"], name, default=0.0)
            for name in self.names
        ], dtype=np.float32)
        self._limits = _numpy(self.robot.get_dof_limits())[0]
        if np.any(self.reference_positions < self._limits[:, 0]) or np.any(
            self.reference_positions > self._limits[:, 1]
        ):
            raise ValueError("Unitree's reference pose is outside this robot's joint limits")

        self.session = ort.InferenceSession(str(model_path), providers=["CPUExecutionProvider"])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if len(inputs) != 1 or inputs[0].shape != [1, 910] or inputs[0].type != "tensor(float)":
            raise ValueError("Expected Unitree's float32 model input [1, 910]")
        if len(outputs) != 1 or outputs[0].shape != [1, 12]:
            raise ValueError("Expected Unitree's model output [1, 12]")
        self.input_name = inputs[0].name
        self.output_name = outputs[0].name
        self.command = np.array([0.0, 0.0, 0.0, 0.8], dtype=np.float32)
        self._physics_subscription = None
        self._timeline_subscription = None
        self._stage_subscription = None
        self.running = False
        self._clear_history()

    def _indices(self, names):
        missing = [name for name in names if name not in self.scene_indices]
        if missing:
            raise ValueError(f"Missing policy joints: {missing}")
        return np.array([self.scene_indices[name] for name in names], dtype=np.int64)

    @staticmethod
    def _setting_for_joint(value, name, default=None):
        if not isinstance(value, dict):
            return float(value)
        matches = [number for pattern, number in value.items() if re.fullmatch(pattern, name)]
        if len(matches) > 1:
            raise ValueError(f"Overlapping settings for {name}")
        if matches:
            return float(matches[0])
        if default is None:
            raise ValueError(f"Missing actuator setting for {name}")
        return default

    def _backend(self, value):
        """Use the initialized view's NumPy or Torch backend for outgoing data."""
        if hasattr(self._template, "detach"):
            import torch
            return torch.as_tensor(value, dtype=self._template.dtype, device=self._template.device)
        return np.asarray(value, dtype=np.float32)

    def _clear_history(self):
        self._history = deque(maxlen=self.settings["history_length"])
        self._previous_body_action = np.zeros(29, dtype=np.float32)
        self._targets = self.reference_positions.copy()
        self.last_actions = None
        self.last_observation = None
        self._step_count = 0

    def configure_drives(self):
        """Apply the source Inspire configuration's gains, limits and armatures."""
        fields = {key: [] for key in ("stiffness", "damping", "effort", "velocity", "armature")}
        for name in self.names:
            rules = [rule for rule in self.settings["actuators"] if any(
                re.fullmatch(pattern, name) for pattern in rule["joint_names_expr"]
            )]
            if len(rules) != 1:
                raise ValueError(f"Expected one actuator group for {name}, found {len(rules)}")
            rule = rules[0]
            for key in fields:
                source_key = {"effort": "effort_limit_sim", "velocity": "velocity_limit_sim"}.get(key, key)
                if source_key not in rule:
                    source_key = {"effort": "effort_limit", "velocity": "velocity_limit"}[key]
                fields[key].append(self._setting_for_joint(rule[source_key], name))
        values = {key: np.array([numbers], dtype=np.float32) for key, numbers in fields.items()}
        for key in ("stiffness", "damping", "effort", "armature"):
            values[key] *= self._torque_scale
        self.robot.set_gains(kps=self._backend(values["stiffness"]), kds=self._backend(values["damping"]))
        self.robot.set_max_efforts(self._backend(values["effort"]))
        self.robot.set_max_joint_velocities(self._backend(values["velocity"]))
        self.robot.set_armatures(self._backend(values["armature"]))
        self.robot.set_enabled_self_collisions(np.array([False]))
        self.robot.set_solver_position_iteration_counts(np.array([4], dtype=np.int32))
        self.robot.set_solver_velocity_iteration_counts(np.array([1], dtype=np.int32))
        self.robot.set_joint_velocity_targets(self._backend(np.zeros_like(self.reference_positions)[None]))

    def reset_to_stand(self, root_height=0.8):
        """Teleport this simulated G1 upright and restore Unitree's reference pose.

        root_height is pelvis height in METRES above world z=0. Keep current x/y;
        use identity orientation (+X forward). Adjust height for a raised floor.
        This is initialization, not a physical-robot damp/ready transition.
        """
        if self.running:
            raise RuntimeError("Stop the controller before resetting its starting pose")
        self.configure_drives()
        positions, _ = self.robot.get_world_poses()
        positions = _numpy(positions).copy()
        positions[0, 2] = root_height / self.meters_per_unit
        self.robot.set_world_poses(self._backend(positions), self._backend([[1.0, 0.0, 0.0, 0.0]]))
        self.robot.set_velocities(self._backend(np.zeros((1, 6), dtype=np.float32)))
        self.robot.set_joint_positions(self._backend(self.reference_positions[None]))
        self.robot.set_joint_velocities(self._backend(np.zeros_like(self.reference_positions)[None]))
        self.command = np.array([0.0, 0.0, 0.0, 0.8], dtype=np.float32)
        self._clear_history()
        self.robot.set_joint_position_targets(self._backend(self._targets[None]))

    def set_command(self, forward=0.0, sideways=0.0, yaw_rate=0.0, height=0.8):
        """Set a request in m/s, m/s, rad/s, metres. DDS can call this later."""
        command = np.array([forward, sideways, yaw_rate, height], dtype=np.float32)
        if not np.isfinite(command).all():
            raise ValueError("Walking command must contain finite numbers")
        self.command = command

    def compute_targets(self):
        """Read state and run ONE policy cycle; returns targets without applying them."""
        if not self.robot.is_physics_handle_valid():
            raise RuntimeError("Articulation handle expired; initialize again after Stop/reload")
        q = _numpy(self.robot.get_joint_positions())[0]
        dq = _numpy(self.robot.get_joint_velocities())[0]
        _, orientations = self.robot.get_world_poses()
        quaternion = _numpy(orientations)[0]
        world_angular_velocity = _numpy(self.robot.get_velocities())[0, 3:]
        obs = np.concatenate((
            _rotate_into_body(quaternion, world_angular_velocity),
            _rotate_into_body(quaternion, np.array([0.0, 0.0, -1.0], dtype=np.float32)),
            self.command,
            (q - self.reference_positions)[self.observation_indices],
            dq[self.observation_indices],
            self._previous_body_action,
        )).astype(np.float32)
        if obs.shape != (91,) or not np.isfinite(obs).all():
            raise ValueError("Invalid policy observation; expected 91 finite values")
        # Isaac Lab fills every history slot with the first observation on reset.
        if not self._history:
            self._history.extend(obs.copy() for _ in range(self.settings["history_length"]))
        else:
            self._history.append(obs)
        history = np.stack(self._history).reshape(1, 910)
        history = np.clip(history, -self.settings["observation_clip"], self.settings["observation_clip"])
        actions = self.session.run([self.output_name], {self.input_name: history})[0]
        if actions.shape != (1, 12) or not np.isfinite(actions).all():
            raise ValueError("Invalid policy actions; expected [1, 12] finite values")
        actions = actions[0].astype(np.float32)
        # Match the source action history: raw leg outputs plus non-leg position
        # targets, BEFORE scaling/offsetting the leg actions. DelayBuffer defaults
        # to zero delay, so no artificial five-cycle delay is introduced here.
        raw_targets = self.reference_positions.copy()
        raw_targets[self.leg_indices] = actions
        self._previous_body_action = raw_targets[self.body_indices].copy()
        targets = self.reference_positions.copy()
        targets[self.leg_indices] += self.settings["action_scale"] * np.clip(
            actions, -self.settings["action_clip"], self.settings["action_clip"]
        )
        # PhysX would enforce these hard joint limits too.
        self._targets = np.clip(targets, self._limits[:, 0], self._limits[:, 1])
        self.last_observation = history.copy()
        self.last_actions = actions.copy()
        return self._targets.copy()

    def update(self, physics_dt):
        """Call once per physics step; infer once per four steps (50 Hz)."""
        if not np.isclose(physics_dt, self.settings["physics_dt"], rtol=0, atol=1e-6):
            raise ValueError("Expected 0.005-second physics steps. Stop, call configure_policy_physics(), then Play again")
        if self._step_count % self.settings["policy_decimation"] == 0:
            self.compute_targets()
        self.robot.set_joint_position_targets(self._backend(self._targets[None]))
        self._step_count += 1

    def start(self):
        """Subscribe to GUI physics. Replaces an active controller from this module."""
        global _active_controller
        import carb
        import omni.physx
        import omni.timeline
        import omni.usd

        if self.running:
            return
        if not omni.timeline.get_timeline_interface().is_playing():
            raise RuntimeError("Press Play and initialize g1_view before starting")
        if _active_controller is not None:
            _active_controller.stop()
        self.configure_drives()
        self._clear_history()
        self._physics_subscription = omni.physx.get_physx_interface().subscribe_physics_step_events(self._on_physics_step)
        self._timeline_subscription = omni.timeline.get_timeline_interface().get_timeline_event_stream().create_subscription_to_pop(self._on_timeline_event)
        self._stage_subscription = omni.usd.get_context().get_stage_event_stream().create_subscription_to_pop(self._on_stage_event)
        self.running = True
        _active_controller = self
        carb.log_info("G1 controller started: 200 Hz physics, 50 Hz policy")

    def stop(self):
        """Remove callbacks. Joint drives keep their last targets until Stop/reset."""
        global _active_controller
        self._physics_subscription = None
        self._timeline_subscription = None
        self._stage_subscription = None
        self.running = False
        if _active_controller is self:
            _active_controller = None

    def _on_physics_step(self, dt):
        if not self.running:
            return
        try:
            self.update(dt)
        except Exception as error:
            import carb
            self.stop()
            carb.log_error(f"G1 controller stopped: {error}")

    def _on_timeline_event(self, event):
        import omni.timeline
        if event.type == int(omni.timeline.TimelineEventType.STOP):
            self.stop()

    def _on_stage_event(self, event):
        import omni.usd
        if event.type in (int(omni.usd.StageEventType.CLOSING), int(omni.usd.StageEventType.OPENED)):
            self.stop()
