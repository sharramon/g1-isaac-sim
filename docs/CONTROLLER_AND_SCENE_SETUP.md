# Unitree G1 controller and scene setup

## Purpose

This note describes how the Unitree Isaac Lab project's keyboard command path connects to its G1 walking controller, what that controller expects from its scene, and why replacing the stage while the task is running caused a shutdown. It records the current findings for the next implementation session; it does not change the external Unitree checkout.

## Project files and runtime roles

The project checkout is mounted in the container at `/home/code/unitree_sim_isaaclab`.

- `sim_main.py` parses the selected Gym task, creates and resets its Isaac Lab environment, sets up DDS and the action provider, creates `SimpleController`, starts it, and runs the simulation loop. A task name containing `Wholebody` selects the `dds_wholebody` action provider.
- `layeredcontrol/robot_control_system.py` contains `SimpleController`. It coordinates the simulation/control loop; the current startup output reports a 100 Hz control frequency.
- `action_provider/action_provider_wh_dds.py` contains `DDSActionProvider`. It is initialized with the task environment and accesses the robot as `self.env.scene["robot"]`. It reads the base velocity/height command, combines it with robot state for the Wholebody policy, and produces the task's robot actions.
- `dds/commands_dds.py` implements `RunCommandDDS`. It subscribes to `rt/run_command/cmd` as a Unitree `String_` and stores the received command for the action provider.
- `send_commands_keyboard.py` captures W/A/S/D/Z/X/C, builds `[x_vel, y_vel, yaw_vel, height]`, converts the list to a string, and publishes it on `rt/run_command/cmd` over DDS domain 1. Its printed `commands:` lines show input processing; the DDS subscriber and task controller are separate parts of the chain.

The runtime path is:

```text
keyboard script
  → DDS domain 1, topic rt/run_command/cmd
  → RunCommandDDS / shared memory
  → DDSActionProvider reads command and task robot state
  → Wholebody policy produces robot actions
  → Isaac Lab task steps its configured robot articulation
```

The controller is not a generic stage-wide robot finder. The action provider is bound to the robot articulation owned by the environment created for the selected task. Its policy and observation/action mappings also assume the matching G1 configuration, joint ordering, and state fields. A USD prim named `G1_Robot` in another stage is not automatically that articulation.

## Current task and G1 expectations

The container's simulator process was launched with:

```text
sim_main.py --device cpu --enable_cameras \
  --task Isaac-Move-Cylinder-G129-Dex1-Wholebody \
  --robot_type g129 --enable_dex1_dds
```

The task therefore creates the task-managed G129 robot and its Wholebody policy/action provider. Startup output showed a 33-joint robot articulation. The keyboard DDS subscriber was visible on `rt/run_command/cmd` in CycloneDDS discovery, and the keyboard process successfully captured keys and printed changing velocity commands.

Those checks establish that the keyboard input and DDS endpoint were present. They do not establish that a manually opened USD stage has been registered as the task's `env.scene["robot"]`.

For a custom scene to use this controller, verify and configure all of the following in the task setup:

1. The robot USD is imported as a physics articulation with its expected joints, joint names/order, and compatible physics properties, rather than only as a visual model.
2. The task's scene configuration registers that articulation under the key `robot` (or the provider is deliberately adapted to a different key).
3. The Wholebody provider uses the matching policy, observation indices/scales, action indices/scales, and G129 robot definition.
4. The environment owns and steps this articulation while the controller is running.
5. The DDS keyboard command is still received on domain 1 and topic `rt/run_command/cmd`.

## Scene replacement failure observed

The custom scene shown in Isaac Sim has a manually authored `/World/G1_Robot` prim. The running application, however, was started by `sim_main.py` with the task above. Opening/replacing the stage after the task environment and controller have been created invalidates their references.

The user enabled the Animation Timeline Window and clicked Play while this task controller was still alive. Play resumed timeline/physics updates, which let the still-running controller touch its old task environment. In this sense the controller was “hanging around” after its stage was replaced: it had not been stopped or rebound to the new scene. The timeline window exposed the stale-reference problem; it was not itself the cause.

The container stdout from the repeatable shutdown included:

```text
A new stage was opened, World or Simulation Object are invalidated...
[DDSActionProvider] Get DDS action failed: weakly-referenced object no longer exists
program exception: weakly-referenced object no longer exists
clean up resources...
```

The Isaac Sim log then showed timeline resume, automatic creation of a temporary PhysicsScene because the stage had none, and `SimulationApp.close`. Docker reported `Exited (0)`. This is a handled application exception and clean shutdown, not evidence of an Animation Timeline extension crash. The missing PhysicsScene notice is not the fatal condition; the invalidated task/environment references held by the still-running controller are.

## Recommended learning and implementation sequence

1. **Start with the GUI, not the task launcher.** The Docker image includes Isaac Sim, while the Unitree checkout's `assets/` directory is mounted into the container. Launch the GUI without `sim_main.py`, open an empty stage, and load the G1 USD from the mounted asset tree. Confirm the Compose command does not automatically start the task before using it for this workflow.
2. **Inspect and test the robot asset.** Determine whether the opened USD contains only visuals or also an articulation and physics setup. Add a ground and physics scene if needed, then verify the robot loads and behaves in a minimal physics check.
3. **Learn the project setup incrementally.** Use `sim_main.py` as a reference, tracing environment creation, then `SimpleController`, then `DDSActionProvider` and the G129 task/robot configuration. Record the policy, observation/action mappings, joint ordering, and articulation configuration before reproducing pieces.
4. **Build toward task control.** Add the compatible articulation and Wholebody policy/controller setup to the custom scene or its task configuration. Reconnect keyboard DDS only after the robot can be stepped safely.
5. **Return to autonomous navigation.** Once custom-scene locomotion works, build a pose-to-velocity goal controller, then add obstacle avoidance/perception as needed.

## Source inspection targets for the next session

Inspect these in order:

1. `sim_main.py`: environment construction/reset, task-based action-provider selection, controller construction/start, simulation loop, and final cleanup.
2. `layeredcontrol/robot_control_system.py`: `SimpleController` start/step/stop behavior and what happens when the environment becomes invalid.
3. `action_provider/action_provider_wh_dds.py`: G129 observation/action mapping, policy loading, command parsing, and robot handle access.
4. The Isaac Lab task and robot configuration referenced by `Isaac-Move-Cylinder-G129-Dex1-Wholebody`: articulation asset, joints, physics, policy weights, and scene registration.
5. `dds/commands_dds.py` and `send_commands_keyboard.py`: DDS lifecycle and command format.

