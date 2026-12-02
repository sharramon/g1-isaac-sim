# Unitree DDS Topic Map

This note summarizes the DDS topics declared by the Unitree Isaac Lab simulator and `xr_teleoperate` paths reviewed on 2026-10-30. Topic use depends on the selected task, robot/hand configuration, and control mode. It is a map of those repositories and SDK interfaces, not a complete inventory of private G1 firmware topics.

## Locomotion and body control

| Topic | Command level / data | Publisher / subscriber | What the receiver does |
| --- | --- | --- | --- |
| `rt/run_command/cmd` | **Simulator-level walking request.** `String_` text encodes forward speed, sideways speed, turning speed, and height. | `send_commands_keyboard.py`, `send_commands_8bit.py`, and `send_commands_route.py` publish; simulator `dds/commands_dds.py` subscribes. | The simulator's locomotion action path interprets the request; a policy generates joint actions. This is a simulator-specific command topic, not the G1's general physical velocity topic. Only Wholebody tasks in the simulator support mobile control. |
| `rt/api/sport/request`, `rt/api/sport/response` | **Robot-level locomotion service request.** SDK calls such as `Move(vx, vy, vyaw)` or `StopMove()` are encoded as service requests, with corresponding replies. | Unitree SDK `LocoClient` publishes requests and reads responses; XR calls it through its motion wrapper. | The G1 locomotion service handles the requested behavior and generates the motor actions. These are request/response topics, not a continuous per-joint command stream. The SDK constructs them internally. |
| `rt/lowcmd` | **Direct low-level motor commands.** `LowCmd_` carries an array of motor command entries, with fields such as target position, velocity, torque, and gains. | XR publishes in debug mode; simulator `dds/g1_robot_dds.py` subscribes. | A low-level controller applies the per-motor targets. The sender must use the correct robot motor layout and command fields. |
| `rt/arm_sdk` | **Arm-focused low-level command.** XR publishes `LowCmd_` entries for arm control through motion mode. | XR publishes in motion mode. | The motion controller blends/applies the user arm commands while retaining control of the lower body. |
| `rt/lowstate` | **Feedback/state, not a command.** `LowState_` has an array of motor states (including positions and velocities) and IMU data. | Simulator publishes; XR and other clients subscribe. | XR reads this feedback to get current robot state for arm control. |
| `rt/api/motion_switcher/request`, `rt/api/motion_switcher/response` | **Control-mode service request**, not a movement vector or motor target. | Unitree SDK `MotionSwitcherClient` publishes requests and reads responses; XR uses it. | Checks, selects, or releases motion-control mode so the intended controller owns the robot. |

The XR arm controller selects `rt/arm_sdk` in motion mode and `rt/lowcmd` in debug mode; they are alternative arm-command outputs for those modes. In short: velocity/service requests describe the desired movement; the locomotion controller turns those into motor actions. `LowCmd_` messages specify motor-level targets directly. State topics report what the motors and sensors are doing.

## From keyboard input to motor targets

There are two keyboard-to-motion paths in the checked-out projects. Both use high-level movement intent as input to a controller, but they run different controllers and should not be mixed up.

### Unitree Isaac Lab simulator keyboard path

The simulator keyboard sender publishes a `String_` on `rt/run_command/cmd`. Its text payload represents `[forward_velocity, sideways_velocity, yaw_velocity, base_height]`. Unitree's SDK is used to publish and receive that DDS message; it does not itself calculate a gait.

The receiver, `dds/commands_dds.py`, copies the text into shared memory. In the Wholebody action provider, `compute_current_observations()` parses the four values and supplies them as part of the policy observation. The policy uses that request together with simulated robot state to produce actions. The action provider maps/scales those actions, combines them with default or separately received targets, and calls `set_joint_position_target(full_action)` on the simulated articulation. This is the point where the simulator receives the joint-position targets.

```text
keyboard -> String_ [vx, vy, yaw rate, height] on rt/run_command/cmd
         -> simulator DDS receiver/shared memory
         -> locomotion policy (request + robot state -> joint actions)
         -> joint targets -> Isaac Lab articulation
```

This topic is specific to the Unitree Isaac Lab simulator. It is not the physical G1's general walk-command topic.

### Physical G1 keyboard/WBC path in G1_teleoperation_desktop

In the desktop project's Walk-Input/WBC setup, keyboard input changes the locomotion request inside the WBC process. The configured `gear_wbc` lower-body policy loads two trained ONNX networks: a Balance policy and a Walk policy. Each control cycle it builds an observation from the robot's measured joint positions and velocities, base orientation/angular velocity, requested motion, and recent action history. For a near-zero motion request it chooses the Balance network; otherwise it chooses the Walk network.

The policy returns lower-body actions. When policy control is enabled (`]`; `o` disables it), the code converts the action vector to target joint angles using `default_angles + action_scale * action` (the checked-in config uses `action_scale: 0.25`). With policy control disabled, it targets the measured lower-body joint positions. Upper-body targets are handled separately by the upper-body policy or teleoperation input.

The WBC process packages body joint position, velocity, and torque targets with configured `kp`/`kd` gains and publishes `LowCmd_` motor commands on `rt/lowcmd_legs`. The mixer combines that stream with arm commands from `rt/lowcmd_arms` and publishes the merged motor-level `LowCmd_` on `rt/lowcmd` for the robot.

```text
keyboard -> desired base velocity -> Balance/Walk ONNX policy + measured robot state
         -> lower-body joint targets -> LowCmd_ on rt/lowcmd_legs
         -> mixer combines legs and arms -> LowCmd_ on rt/lowcmd -> physical G1
```

Here the policy and command-to-joint mapping run on the desktop; the robot receives per-motor commands. This differs from `LocoClient.Move(...)`, where the SDK sends a high-level request to Unitree's onboard locomotion service, whose internal gait controller is not implemented in this repository. `rt/run_command/cmd` is not used for this physical WBC path.

## Hand teleoperation

For these command/state pairs, XR publishes commands and subscribes to state; the Isaac Lab simulator subscribes to commands and publishes state.

| Topics | Command level / data | Type and use |
| --- | --- | --- |
| `rt/dex3/left/cmd`, `rt/dex3/right/cmd`; matching `/state` topics | **Hand motor-level command and feedback**, scoped to one hand at a time. | `HandCmd_`, `HandState_`. XR: `teleop/robot_control/robot_hand_unitree.py`; simulator: `dds/dex3_dds.py`. |
| `rt/dex1/left/cmd`, `rt/dex1/right/cmd`; matching `/state` topics | **Gripper motor-level command and feedback**, scoped to one gripper at a time. | `MotorCmds_`, `MotorStates_`. XR: `teleop/robot_control/robot_hand_unitree.py`; simulator: `dds/gripper_dds.py`. |
| `rt/inspire/cmd`, `rt/inspire/state` | **Hand motor-level command and feedback** for Inspire DFX. | `MotorCmds_`, `MotorStates_`. XR: `teleop/robot_control/robot_hand_inspire.py`; simulator: `dds/inspire_dds.py`. |
| `rt/inspire_hand/ctrl/l`, `rt/inspire_hand/ctrl/r`; matching `/state/l`, `/state/r` topics | **Hand command and feedback** for Inspire FTP; separate interface from DFX. | Inspire SDK-specific types. XR: `teleop/robot_control/robot_hand_inspire.py`. |

## Simulator coordination and auxiliary topics

| Topic | Direction / source | Type and purpose |
| --- | --- | --- |
| `rt/reset_pose/cmd` | XR simulation mode publishes; simulator `dds/reset_pose_dds.py` subscribes | `String_` reset category command. |
| `rt/sim_state` | Simulator publishes; XR `teleop/utils/sim_state_topic.py` subscribes | `String_` simulator state data. |
| `rt/sim_state_cmd` | Simulator `dds/sim_state_dds.py` subscribes | `String_` simulator state command input. |
| `rt/rewards_state`, `rt/rewards_state_cmd` | Simulator publishes state and subscribes to commands | `String_` reward/status exchange; auxiliary to locomotion and teleoperation. |

## What is outside this inventory

The list covers topic declarations found in the reviewed simulator and XR application paths, plus the Unitree SDK locomotion and motion-switcher service wrappers. Which entries are active depends on task, hand, and mode. It does not enumerate every topic that G1 firmware may use internally; application repositories and the public SDK do not reveal all private firmware interfaces.

XR hand/head tracking and camera streaming also use communication paths outside these DDS topics. In particular, the headset tracking path and image streaming should not be mistaken for the G1 motor-control topics.

For future navigation, the intended conceptual path is:

```text
sensors and robot state -> localization / mapping -> Nav2 velocity request
    -> locomotion controller or supported Unitree API -> motor actions
```

Nav2 would need sensor, odometry, and coordinate-frame interfaces as well as a bridge from its velocity output to a supported locomotion interface. A received DDS command alone does not provide balance or gait generation.

## Source files

- [Unitree simulator repository](https://github.com/unitreerobotics/unitree_sim_isaaclab)
- [Simulator command receiver](https://github.com/unitreerobotics/unitree_sim_isaaclab/blob/main/dds/commands_dds.py)
- [Simulator G1 DDS bridge](https://github.com/unitreerobotics/unitree_sim_isaaclab/blob/main/dds/g1_robot_dds.py)
- [Simulator keyboard publisher](https://github.com/unitreerobotics/unitree_sim_isaaclab/blob/main/send_commands_keyboard.py)
- [Simulator Wholebody action provider](https://github.com/unitreerobotics/unitree_sim_isaaclab/blob/main/action_provider/action_provider_wh_dds.py)
- [XR arm controller](https://github.com/unitreerobotics/xr_teleoperate/blob/main/teleop/robot_control/robot_arm.py)
- [XR hand controllers](https://github.com/unitreerobotics/xr_teleoperate/blob/main/teleop/robot_control/robot_hand_unitree.py), [Inspire hand controller](https://github.com/unitreerobotics/xr_teleoperate/blob/main/teleop/robot_control/robot_hand_inspire.py)
- [XR motion wrapper](https://github.com/unitreerobotics/xr_teleoperate/blob/main/teleop/utils/motion_switcher.py)
- [Unitree G1 locomotion client](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/g1/loco/g1_loco_client.py)
- [SDK request/response topic construction](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/core/channel_name.py)
- [SDK motion-switcher client](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/comm/motion_switcher/motion_switcher_client.py)
- G1_teleoperation_desktop physical WBC: `Isaac-GR00T/external_dependencies/GR00T-WholeBodyControl/gr00t_wbc/control/policy/g1_gear_wbc_policy.py`, `gr00t_wbc/control/envs/g1/utils/command_sender.py`, and `lowcmd_middleware.py` (host checkout: `~/G1_teleoperation_desktop`).
