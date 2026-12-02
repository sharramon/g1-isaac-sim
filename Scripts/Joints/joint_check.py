import json
from pathlib import Path


def check_joints(joint_names):
    # Load the expected names from the JSON beside this module.
    config_path = Path(__file__).with_name("wholebody_policy_joints.json")

    with config_path.open(encoding="utf-8") as file:
        expected = json.load(file)

    # Use the names from the currently loaded robot.
    scene_names = list(joint_names)
    scene_indices = {
        name: index
        for index, name in enumerate(scene_names)
    }

    if len(scene_indices) != len(scene_names):
        raise ValueError("The robot contains duplicate joint names")

    required_names = set(
        expected["body_joints"] + expected["leg_output_joints"]
    )

    missing = sorted(required_names - set(scene_indices))

    if missing:
        raise ValueError(f"Missing policy joints: {missing}")

    # Preserve the order required by each policy list.
    body_indices = [
        scene_indices[name]
        for name in expected["body_joints"]
    ]

    leg_output_indices = [
        scene_indices[name]
        for name in expected["leg_output_joints"]
    ]

    return {
        "scene_indices": scene_indices,
        "body_indices": body_indices,
        "leg_output_indices": leg_output_indices,
    }
