"""Motor settings, state access, and recorded-pose reset for the scene robot."""

import carb
import json
import re
import numpy as np
import omni.usd

from pathlib import Path
from pxr import UsdGeom, UsdPhysics

from Control.joint_settings import joint_setting, load_joint_settings


def configure_policy_physics():
    """Configure 200 Hz, Z-up physics before Play, using the stage's units.

    This is scene setup, so it belongs on the simulation/control side. The word
    "policy" means these physics settings meet the model's requirements; this
    function does not run the model. It is module-level because main.py calls
    it before Play, before an initialized G1Controller can be constructed.
    """
    import omni.timeline
    from pxr import PhysxSchema

    if not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Stop the timeline before configuring policy physics")
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("No stage is open")
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        raise ValueError("The G1 policy requires a Z-up scene")
    scenes = [prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
    if len(scenes) > 1:
        raise ValueError("Expected one PhysicsScene for the G1 policy")
    scene = (
        UsdPhysics.Scene(scenes[0]) if scenes
        else UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    )
    dt = load_joint_settings()["physics_dt"]
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr().Set(
        round(1.0 / dt)
    )
    # A centimetre stage needs gravity 981 in stage units, not 9.81.
    scene.CreateGravityDirectionAttr().Set((0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(
        9.81 / UsdGeom.GetStageMetersPerUnit(stage)
    )


class G1Controller:
    """Configure and interact with the simulated robot.

    Responsibilities are separated by what each component does:
    - G1Controller configures motors, reads state, resets poses, and sends targets.
    - G1Policy converts measurements and a movement request into joint targets.
    - G1Balance schedules the repeated read/calculate/apply cycle.

    load_drive_settings() reads motor parameters into the robot's joint order;
    configure_drives() applies those parameters to the simulator. Both belong
    here because they configure the robot's actuators, even though their values
    are stored in wholebody_policy_settings.json.

    The module-level configure_policy_physics() handles scene-wide timestep and
    gravity setup before Play. It could move to a scene setup module if that
    setup grows; it remains outside G1Policy because it changes the simulator.
    """

    def __init__(self, g1_view):
        self.robot = g1_view
        self.joint_names = tuple(self.robot.dof_names)
        self.reset_positions = None
        self.hold_positions = None
        self.joint_limits = np.asarray(
            self.robot.get_dof_limits(), dtype=np.float32
        )[0].copy()
        self.load_drive_settings()

    def load_drive_settings(self):
        """Read motor parameters and arrange them in simulator joint order.

        Loading stiffness, damping, effort/velocity limits, and armature prepares
        actuator configuration. Calculating the model's actions is G1Policy's job.
        """
        # Motor settings are stored in the articulation's joint order.
        settings = load_joint_settings()
        shape = (1, len(self.joint_names))
        self.stiffness = np.zeros(shape, dtype=np.float32)
        self.damping = np.zeros(shape, dtype=np.float32)
        self.effort_limits = np.zeros(shape, dtype=np.float32)
        self.velocity_limits = np.zeros(shape, dtype=np.float32)
        self.armatures = np.zeros(shape, dtype=np.float32)

        for index, name in enumerate(self.joint_names):
            # Find the actuator group responsible for this joint.
            groups = [
                group
                for group in settings["actuators"]
                if any(
                    re.fullmatch(pattern, name)
                    for pattern in group["joint_names_expr"]
                )
            ]

            if len(groups) != 1:
                raise ValueError(
                    f"Expected one actuator group for {name}"
                )

            group = groups[0]

            self.stiffness[0, index] = joint_setting(
                group["stiffness"], name
            )
            self.damping[0, index] = joint_setting(
                group["damping"], name
            )

            effort_setting = group.get(
                "effort_limit_sim",
                group.get("effort_limit"),
            )
            self.effort_limits[0, index] = joint_setting(
                effort_setting, name
            )
            self.velocity_limits[0, index] = joint_setting(
                group.get("velocity_limit_sim", group.get("velocity_limit")),
                name,
            )
            self.armatures[0, index] = joint_setting(group["armature"], name)

        # Save the unit conversion information for the other methods.
        stage = omni.usd.get_context().get_stage()
        self.meters_per_unit = UsdGeom.GetStageMetersPerUnit(stage)
        kilograms_per_unit = UsdPhysics.GetStageKilogramsPerUnit(stage)

        self.torque_scale = 1.0 / (
            kilograms_per_unit * self.meters_per_unit**2
        )

    def configure_drives(self):
        """Apply the stored motor and articulation settings to the robot.

        This changes how the simulated motors respond to joint targets. It is
        separate from G1Policy, which calculates what those targets should be.
        """
        # Apply the stored motor settings to the simulated robot.
        self.robot.set_gains(
            kps=self.stiffness * self.torque_scale,
            kds=self.damping * self.torque_scale,
        )
        self.robot.set_max_efforts(
            self.effort_limits * self.torque_scale
        )
        self.robot.set_max_joint_velocities(self.velocity_limits)
        # Armature is added rotational inertia and uses the same kg*length^2
        # conversion as angular gains and torque limits.
        self.robot.set_armatures(self.armatures * self.torque_scale)
        # Match the source Inspire wholebody robot's articulation settings.
        self.robot.set_enabled_self_collisions(np.array([False]))
        self.robot.set_solver_position_iteration_counts(
            np.array([4], dtype=np.int32)
        )
        self.robot.set_solver_velocity_iteration_counts(
            np.array([1], dtype=np.int32)
        )

    def reset_pose(self, restore_root=False):
        """Restore recorded joints, leaving the scene root transform by default."""
        pose_path = (
            Path(__file__).resolve().parent.parent
            / "Joints"
            / "g1_reset_pose.json"
        )

        with pose_path.open(encoding="utf-8") as file:
            pose = json.load(file)

        # Match by name so the JSON's ordering does not matter.
        self.reset_positions = np.array([[
            pose["joint_positions_rad"][name]
            for name in self.joint_names
        ]], dtype=np.float32)

        # Root restoration is an explicit reset operation, not part of startup.
        # Existing unlabelled recordings use centimetres; angles stay radians.
        if restore_root:
            recorded_units = float(pose.get("meters_per_unit", 0.01))
            if not np.isfinite(recorded_units) or recorded_units <= 0:
                raise ValueError("Recorded meters_per_unit must be finite and positive")
            root_position = np.asarray(pose["root_world_position"], dtype=np.float64)
            if root_position.shape != (3,) or not np.isfinite(root_position).all():
                raise ValueError("Recorded root position must contain three finite values")
            root_position *= recorded_units / self.meters_per_unit
            self.robot.set_world_poses(
                root_position[None, :].astype(np.float32),
                np.array([pose["root_world_orientation_wxyz"]], dtype=np.float32),
            )
        self.robot.set_velocities(
            np.zeros((1, 6), dtype=np.float32)
        )
        self.robot.set_joint_positions(self.reset_positions)
        self.robot.set_joint_velocities(
            np.zeros_like(self.reset_positions)
        )

    def reset_to_stand(self, joint_positions, preserve_joint_indices=()):
        """Keep the current scene root transform and initialize standing joints.

        The original reset file is never edited. This is an explicit simulation
        initialization, not an assumption that any saved leg pose is suitable
        for starting the learned balance controller. Selected joints can keep
        their recorded angles, allowing the arms to hold a user-chosen pose.
        """
        # Copy before merging: the input can be a view of policy reference
        # angles, which must stay unchanged when the requested arms differ.
        joint_positions = np.array(joint_positions, dtype=np.float32, copy=True)
        if joint_positions.shape != (1, len(self.joint_names)):
            raise ValueError("Standing targets must have shape (1, joint_count)")
        if (
            not np.isfinite(joint_positions).all()
            or np.any(joint_positions[0] < self.joint_limits[:, 0])
            or np.any(joint_positions[0] > self.joint_limits[:, 1])
        ):
            raise ValueError("Policy standing pose is outside this robot's joint limits")

        self.reset_pose()
        if len(preserve_joint_indices):
            joint_positions[0, preserve_joint_indices] = (
                self.reset_positions[0, preserve_joint_indices]
            )
            if (
                not np.isfinite(joint_positions).all()
                or np.any(joint_positions[0] < self.joint_limits[:, 0])
                or np.any(joint_positions[0] > self.joint_limits[:, 1])
            ):
                raise ValueError("Recorded held joints are outside this robot's joint limits")
        self.robot.set_joint_positions(joint_positions)
        self.robot.set_joint_velocities(np.zeros_like(joint_positions))
        self.set_joint_targets(joint_positions)
        carb.log_info("Standing joints initialized; scene root transform unchanged")

    def read_state(self):
        """Return copies of one robot's measurements, without stepping physics.

        Joint positions/velocities are in radians and radians per second.
        Root position and linear velocity use stage distance units; orientation
        is a world-frame w,x,y,z quaternion, and angular velocity is world-frame
        radians per second. Each returned array describes one robot (no batch).
        """
        positions, orientations = self.robot.get_world_poses()
        velocities = self.robot.get_velocities()
        return {
            "joint_positions": self.robot.get_joint_positions()[0].copy(),
            "joint_velocities": self.robot.get_joint_velocities()[0].copy(),
            "root_position": positions[0].copy(),
            "root_orientation_wxyz": orientations[0].copy(),
            "root_linear_velocity_world": velocities[0, :3].copy(),
            "root_angular_velocity_world": velocities[0, 3:].copy(),
        }

    def set_joint_targets(self, positions):
        # Give the drives target angles to maintain.
        # This method sends targets without teleporting the robot.
        positions = np.asarray(positions, dtype=np.float32)
        if (
            positions.shape != (1, len(self.joint_names))
            or not np.isfinite(positions).all()
        ):
            raise ValueError("Expected finite targets shaped (1, joint_count)")
        self.robot.set_joint_velocity_targets(
            np.zeros_like(positions)
        )
        self.robot.set_joint_position_targets(positions)

        self.hold_positions = positions.copy()

    def reset_and_hold(self):
        self.configure_drives()
        self.reset_pose(restore_root=True)
        self.set_joint_targets(self.reset_positions)

        carb.log_info("Recorded initial pose restored; hold enabled")
