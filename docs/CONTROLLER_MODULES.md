# Scene controller module split

## Responsibilities

The current entry point is `Scripts/main.py`, which imports the modules in
`Scripts/Control/`. The older `Scripts/g1_control.py` adapter is separate and is
not used by this entry point.

| File | Responsibility |
| --- | --- |
| `Scripts/Control/g1_control.py` | Motor configuration, recorded-pose reset, state measurements, and joint targets. |
| `Scripts/Control/g1_policy.py` | ONNX loading, observations, history, inference, and policy reference angles. |
| `Scripts/Control/g1_balance.py` | Movement commands, inference cadence, and physics callback lifecycle. |
| `Scripts/Control/joint_settings.py` | Shared JSON loading and joint-name pattern matching. |
| `Scripts/main.py` | Configure physics, find the articulation, and start the standing policy. |

`G1Controller.reset_positions` contains the recorded angles from
`Scripts/Joints/g1_reset_pose.json`, shaped `(1, joint_count)` for the simulator.
`G1Policy.reference_positions` contains the model's configured reference angles,
shaped `(joint_count,)`. Resetting the robot does not change the policy reference.

The controller's `read_state()` returns copies of the joint and root measurements
for one robot. Root orientation uses quaternion order `w,x,y,z`; root velocities
are in world coordinates. Distance values use the scene's stage units.

## Starting the standing policy

`main.start_main()` configures a single Z-up PhysicsScene for 0.005-second steps
and gravity in the stage's units, then starts physics and initializes the robot.
It loads ONNX and calls `balance.start()` with a zero-speed command and requested
body height of 0.8 metres. Physics configuration is authored in the open stage;
the script does not save the USD file automatically.

`balance.start()` leaves the robot's current root position/orientation untouched
and initializes its standing joints to the policy reference pose. Recorded arm
targets are then requested through the balance loop. Waist and fingers use policy
reference targets. It does not overwrite `g1_reset_pose.json`. Place the robot
upright above the actual floor while physics is stopped; startup does not choose
a spawn location or height.

`G1Policy` builds 91-value observations and keeps ten frames of history, filling
the initial history with repeated copies of the first frame. Each inference
receives float32 `[1, 910]` and returns 12 leg actions. Leg targets are the policy
reference angles plus the clipped actions multiplied by 0.25. Arms hold the
recorded targets on every cycle; waist and fingers hold policy reference angles.
The model's reference angles stay unchanged when the requested arms differ.
The previous-action input includes the requested absolute arm targets, and the
joint-position input still measures actual arm offsets from the model reference.
The robot interface enforces joint limits.

`G1Balance` registers a pre-physics-step callback. It evaluates ONNX on steps
0, 4, 8, and so on, giving 50 Hz inference with 200 Hz physics. The callback
sets joint targets but never steps the simulator itself. Timeline Stop, scene
changes, and `main.stop_main()` detach the callbacks. Starting a second balance
object replaces the previous active loop.

If a callback encounters an invalid observation/action, expired handle, or wrong
timestep, it detaches the loop, pauses physics, and logs the error. Inspect
`main.balance.last_error` for the message. Pause/resume without an error retains
the current history; Stop requires initialization of a fresh articulation.

## Commands and recorded reset

After startup, commands can be changed in the Script Editor:

```python
import main as g1_main

g1_main.balance.set_command()             # Request standing at 0.8 m height.
g1_main.balance.set_command(forward=0.1)  # Request forward walking at 0.1 m/s.
g1_main.stop_main()                      # Detach the loop and stop physics.
```

First verify that a zero-speed command produces a stable stand in the scene.
The command fields are forward speed (m/s), sideways speed (m/s), yaw rate
(rad/s), and requested height (metres). No DDS publisher is required.

`g1_main.balance.reset_and_hold()` stops inference and restores your exact
recorded pose with fixed joint targets. It does not actively balance.
`g1_main.balance.start()` restarts the policy from its reference joint stance.

## Reload in Isaac Sim

Run `Scripts/Launch/reload_main.py` in the Script Editor after saving changes.
It stops the existing startup, executes saved source for all split modules in
dependency order, and calls `main.start_main()`. This replaces the earlier snippet
that only reloaded `g1_control` and `main`.

The helper uses the container path `/workspace/Isaac_test/Scripts`. Its host
counterpart is `~/g1-isaac-sim/Scripts` on this machine.

## Offline verification

Run from the workspace using the Python environment in the running container:

```bash
docker exec CONTAINER_NAME conda run --no-capture-output -n unitree_sim_env \
  python /workspace/Isaac_test/tests/check_g1_controller_split.py
```

Replace `CONTAINER_NAME` with the running Isaac Sim container's name. These checks
use a simulated Python interface rather than the live scene. They verify recorded
reset and policy-reference separation, joint ordering, motor unit conversion,
state copies, real-model observations/targets against the original adapter,
inference cadence, target limits, history reset, and callback cleanup/error
handling. An interactive standing/walking check is still needed in Isaac Sim;
offline model parity does not establish physical stability in this scene.
