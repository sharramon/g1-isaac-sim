# Make a New Room Scene

## Goal

Create a room visually in Isaac Sim, save it as a standalone USD asset, then load it into the existing `unitree_sim_isaaclab` G1 task. Keep the room asset independent from the robot and its control code so it can be reused or changed without editing the robot asset.

## Current starting point

- The Unitree checkout is `~/unitree_sim_isaaclab`.
- The working mobile task is `Isaac-Move-Cylinder-G129-Dex1-Wholebody`. It has already launched with the G1 and is the starting point for preserving whole-body locomotion and control.
- The task scene configuration is in `tasks/g1_tasks/move_cylinder_g1_29dof_dex1_wholebody/move_cylinder_g1_29dof_dex1_hw_env_cfg.py`. Shared scene pieces are in `tasks/common_scene/`.
- A recent long-running GUI session logged Vulkan GPU allocation failures and became unresponsive. This is an issue to monitor in future runs; it does not mean Docker is unsuitable for scene authoring.

## Room design

Start with a simple room of about 8 m by 8 m:

- A floor and four walls, with a doorway left open.
- Two tables and four chairs.
- Three or four small objects on the tables.
- Clear floor area for the G1 to maneuver.

Build the rough layout from cubes in the Isaac Sim GUI, then use USD furniture assets where helpful. Add static colliders to the floor, walls, tables, and chairs so the robot cannot pass through them. Check whether the task already provides a ground plane or floor before adding another one.

## USD organization

Save a single `room.usd` first. One file is enough for the prototype. Use references for reusable furniture assets. If the scene later benefits from separate authoring layers, split it into files such as:

```text
room.usd          # composed room stage
geometry.usd      # floor, walls, and furniture
physics.usd       # colliders and physics materials
lighting.usd      # lights
```

These can be composed as sublayers. Variants can be added later for switchable room or furniture arrangements; they are not required for the first room.

Suggested save location in the Unitree checkout:

```text
assets/custom_rooms/room.usd
```

The current Docker launch mounts the checkout's `assets/` directory read-only at `/home/code/unitree_sim_isaaclab/assets`. If the room is saved at the suggested host path, the corresponding USD path from inside that container is:

```text
/home/code/unitree_sim_isaaclab/assets/custom_rooms/room.usd
```

## Load the room into the G1 task

Add the room as an asset in the Isaac Lab scene configuration, keeping the existing G1 articulation and control setup. The configuration will follow this pattern:

```python
room = AssetBaseCfg(
    prim_path="{ENV_REGEX_NS}/Room",
    spawn=sim_utils.UsdFileCfg(
        usd_path="/home/code/unitree_sim_isaaclab/assets/custom_rooms/room.usd"
    ),
)
```

Use the room USD's container-visible path when running through Docker. Avoid creating a duplicate ground plane if the room already supplies a collidable floor or the task supplies one.

## Recommended sequence

1. Relaunch the existing `Wholebody` task and confirm the G1 locomotion/control setup still works.
2. Create and save a basic room USD visually in Isaac Sim.
3. Open the saved USD by itself and inspect the layout and colliders.
4. Reference the room from the task's scene configuration while retaining the G1 articulation and control configuration.
5. Run the task and check floor contact, wall/furniture collisions, and clearances while walking around the room.
6. Split the USD into layers or add variants only when a concrete reuse or editing need appears.

Loading a G1 and a room does not itself provide autonomous destination navigation. The existing task supplies mobile whole-body control; autonomous goal selection and navigation remain separate project work.
