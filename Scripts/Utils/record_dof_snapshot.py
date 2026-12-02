"""Save the current DOF names, simulator indices, and positions to JSON."""

import json

import carb


def save_dof_snapshot(articulation, output_path):
    """Write one initialized articulation's current DOF state to a JSON file.

    For the G1 articulation, the saved positions are joint angles in radians.
    Call this while physics is running and after ``articulation.initialize()``.
    """
    if articulation is None:
        raise ValueError("articulation must not be None")

    dof_names = list(articulation.dof_names)
    positions = articulation.get_joint_positions()[0].tolist()

    if len(dof_names) != len(positions):
        raise ValueError(
            f"Found {len(dof_names)} DOF names but {len(positions)} positions"
        )

    snapshot = {
        "articulation_prim_paths": list(articulation.prim_paths),
        "dof_count": len(dof_names),
        "dofs": [
            {
                "index": index,
                "name": name,
                "position": positions[index],
            }
            for index, name in enumerate(dof_names)
        ],
    }

    with open(output_path, "w", encoding="utf-8") as file:
        json.dump(snapshot, file, indent=2)

    carb.log_info(f"Saved {len(dof_names)} DOFs to {output_path}")
    return snapshot
