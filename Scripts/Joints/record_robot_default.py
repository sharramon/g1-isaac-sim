import json
from pathlib import Path

import omni.usd
import omni.timeline
import omni.physx
import omni.physics.tensors as tensors

timeline = omni.timeline.get_timeline_interface()
assert timeline.is_stopped(), "Click Stop before recording"

output = Path(
    "/workspace/Isaac_test/Scripts/Joints/g1_reset_pose.json"
)
stage = omni.usd.get_context().get_stage()
physx = omni.physx.get_physx_interface()

try:
    # Create the physics objects without advancing simulation.
    physx.force_load_physics_from_usd()
    physx.start_simulation()

    simulation = tensors.create_simulation_view("numpy")
    simulation.set_subspace_roots("/")

    robot = simulation.create_articulation_view(
        "/World/G1_Robot/pelvis"
    )
    assert robot.count == 1, "Expected exactly one robot"

    names = list(robot.shared_metatype.dof_names)
    angles = robot.get_dof_positions()[0].copy()
    root = robot.get_root_transforms()[0].copy()

    # Tensor root transforms use x,y,z,qx,qy,qz,qw.
    pose = {
        "stage": stage.GetRootLayer().identifier,
        "root_world_position": root[:3].tolist(),
        "root_world_orientation_wxyz": [
            float(root[6]),
            float(root[3]),
            float(root[4]),
            float(root[5]),
        ],
        "joint_positions_rad": {
            name: float(angle)
            for name, angle in zip(names, angles)
        },
    }

    # Refuse to overwrite an existing recording accidentally.
    with output.open("w", encoding="utf-8") as file:
        json.dump(pose, file, indent=2)

    print(f"Recorded {len(names)} joint angles to {output}")

finally:
    tensors.reset()
    physx.reset_simulation()