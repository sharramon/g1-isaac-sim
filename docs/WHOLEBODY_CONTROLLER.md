# Wholebody policy adapter for the scene G1

This document describes the older `Scripts/g1_control.py` adapter. For the current
`Scripts/main.py` and `Scripts/Control/` modules, see
[Scene controller module split](CONTROLLER_MODULES.md).

`Scripts/g1_control.py` runs Unitree's existing `policy.onnx` through the
`isaacsim.core.prims.Articulation` returned by `get_robot_joints`. It does not
create an Isaac Lab task, replace the stage, or start another simulation loop.

## Files and responsibilities

- `Scripts/g1_control.py`: model loading, observations, inference, joint targets,
  drive setup and physics callback lifecycle.
- `Scripts/Joints/wholebody_policy_joints.json`: expected body and leg-output order.
- `Scripts/Joints/wholebody_policy_settings.json`: copied from the local Unitree
  Inspire Wholebody configuration using Python's AST reader. Contains the
  reference joint angles, drive parameters, arm observation order and timing.
- `Scripts/main.py`: the user's articulation discovery and controller startup.
  It has not been rewritten by this change.

The settings source is `robots/unitree.py:G129_CFG_WITH_INSPIRE_WHOLEBODY` in
`~/unitree_sim_isaaclab`. The policy input/action contract comes
from `action_provider/action_provider_wh_dds.py:DDSRLActionProvider`.

## Start in the custom scene

Use the GUI-only launcher for this workflow. The Compose default launches the
reference Unitree task; override it as in the existing workflow:

```bash
docker compose -f compose_start_unitree.yaml run --rm isaacsim \
  conda run --no-capture-output -n unitree_sim_env python \
  /workspace/Isaac_test/launch_gui_only.py --enable_cameras
```

Open your custom scene. With the timeline **stopped**, run this in the Script
Editor once to set 200 Hz physics and gravity in the existing PhysicsScene:

```python
import sys
scripts_path = "/workspace/Isaac_test/Scripts"
if scripts_path not in sys.path:
    sys.path.insert(0, scripts_path)

from g1_control import configure_policy_physics
configure_policy_physics()
```

This edits the open stage's physics settings. It requires a Z-up stage and one
PhysicsScene. It converts gravity using the stage's metres-per-unit value.

Press Play, then run your main articulation setup. Immediately after
`g1_view.initialize()` and your `check_joints` call, the startup code is:

```python
from g1_control import G1Controller

controller = G1Controller(g1_view, joint_mapping)
controller.reset_to_stand(root_height=0.8)
controller.start()
```

`joint_mapping` is the result of `check_joints(g1_view.dof_names)`. The class also
supports `G1Controller(g1_view)` and validates the mapping internally. In the
checked local tree, `Scripts/Joints/joint_check.py` is still empty; paste the
previously discussed function there before importing it from main.

`reset_to_stand` teleports this simulated robot to Unitree's reference joint pose,
zeros velocities, points it along world +X and keeps its current world x/y. The
pelvis height argument is in metres above world z=0; 0.8 assumes the reference flat
floor at z=0. It is not a physical-robot ready sequence. Runtime joint settings
include torque/gain/armature conversion for the USD distance and mass units.

The first command is zero velocity at a requested height of 0.8 m. No keyboard or
DDS publisher is required for this initial standing attempt.

## Commands and stopping

Call these on the retained `controller` object in the same Python process:

```python
controller.set_command(forward=0.1)
controller.set_command()  # request zero velocity and 0.8 m height
controller.stop()
```

`stop()` removes the policy callbacks. Physics and joint drives retain their last
targets. Use the timeline's Stop button to stop and reset the simulation. The
controller detaches automatically on timeline Stop and scene close/open; after
that initialize a fresh articulation and controller. Pause preserves the current
history for resuming.

Starting another controller through the same imported `g1_control` module stops
the previous one. Stop it before reloading that module during development.

For a non-actuating model probe, construct the controller and call
`targets = controller.compute_targets()`. This advances its policy history and
returns angles but does not apply targets. `last_observation` and `last_actions`
make the generated values inspectable.

## What is reused and adapted

The real model metadata was inspected inside `unitree_sim_env`: float32 `obs`
has shape `[1, 910]`; `actions` has shape `[1, 12]`.

Each frame contains 91 values: body angular velocity (3), body-frame gravity
direction (3), movement/height request (4), leg/arm position errors (26), leg/arm
velocities (26), and previous body-action values (29). Ten frames are flattened
oldest to newest. The first frame fills all ten slots, as in Isaac Lab's
CircularBuffer. The source DelayBuffer defaults to zero lag; its size of five
does not mean five cycles of delay.

At each inference, the raw leg outputs are scaled by 0.25 and added to the
reference joint angles. Leg actions in the previous-action observation remain
raw, matching the source. Waist/arm values in that history are position targets.
The policy runs every four 0.005-second physics steps (50 Hz); the GUI continues
to step physics at 200 Hz independently of rendering.

This initial adapter holds arms, waist and Inspire fingers at the configured
reference angles. The source application can override arms/hands with DDS motor
commands; those streams are not connected here. Only `set_command` is exposed for
the later DDS walking-request hookup. The runtime mapping does not assume body
DOFs occupy the scene's first 29 indices.

Joint target values are constrained to the articulation's hard joint limits.
The room's geometry, contact material, robot masses/inertias, USD scaling and
colliders still belong to your scene. Matching names and model tensors alone
does not demonstrate a balanced stand in that scene.

## Verification

The offline check uses the real ONNX model, synthetic articulation data and the
observation/action methods extracted from the checked-out Unitree provider. It
does not attach to the running GUI or command the scene robot:

```bash
docker exec CONTAINER_NAME conda run --no-capture-output -n unitree_sim_env \
  python /workspace/Isaac_test/tests/check_g1_policy_adapter.py
```

Use the name of your running GUI-only container in place of `CONTAINER_NAME`.
Four offline checks passed on 2026-10-31: parity with Unitree's observations and
targets over 15 cycles with the real model, equivalent targets with reversed
scene joint order, rejection of an incorrect physics timestep, and quaternion
world-to-body rotation. Reference parity supplies the same arm position targets
through the source application's arm-command input as this adapter holds locally.

The controller still needs an interactive standing/walking check in your scene;
offline checks cannot establish its physical behavior.
