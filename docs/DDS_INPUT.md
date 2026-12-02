# DDS movement input for the custom G1

For a plain-language overview, open [From key press to footstep](architecture/DDS_FLOW.html).
It includes a selectable flowchart and a browser-only demonstration of the speed
ramp and command timeout. The page does not connect to or control the robot.

## Scripts

| File | Runs in | Purpose |
| --- | --- | --- |
| `Scripts/Launch/start_robot.py` | Isaac Sim Script Editor | Start the robot in centimetre or metre scenes, handle inertia, start balancing, and attach DDS. |
| `Scripts/send_commands_keyboard.py` | Separate terminal Python process | Read keyboard keys and publish movement requests at 50 Hz. |
| `Scripts/DDS/g1_command_receiver.py` | Existing Isaac Sim process | Receive requests and call `main.balance.set_command()` on GUI updates. |
| `Scripts/Launch/start_dds_input.py` | Isaac Sim Script Editor | Load the receiver and attach it to the initialized balance controller. |
| `Scripts/Launch/hang_robot.py`, `release_robot.py` | Isaac Sim Script Editor | Optional: hang the robot still like a gantry (balance off), then balance again. DDS stays attached. |

This uses Unitree's DDS domain 1 and `rt/run_command/cmd` topic with the SDK's
`std_msgs.msg.dds_.String_` type. The string payload is a four-number list:
`[forward_m_s, sideways_m_s, yaw_rad_s, height_m]`. It remains in SI units even
when the stage uses centimetres. It is compatible with the external Unitree
checkout's `send_commands_keyboard.py` and `sim_main.py` Wholebody command path.

The local GUI-only input module `Scripts/Control/g1_input.py` is an alternative
to this DDS path. Starting either input source stops the other module's active
input. Older keyboard snippets pasted directly into Script Editor must be
disconnected separately if still active.

## Start the receiver in Isaac Sim

The working inertia-test startup is saved as `Scripts/Launch/start_robot.py`.
With the centimetre or metre scene open, run this file in Script Editor:

```text
/workspace/Isaac_test/Scripts/Launch/start_robot.py
```

It initializes the robot, applies the tested inertia correction in centimetre
scenes, retains the original body inertias in metre scenes, starts recorded-arm
balancing, and attaches the DDS receiver. Wait for
`G1 STARTUP: ready`, then launch the keyboard sender in the host terminal.
No additional `main.start_main()` or receiver-start command is needed.

The centimetre branch assumes the tested asset's unconverted explicit inertias.
Recheck that branch before reusing it with already corrected centimetre assets.
Startup leaves the robot's root position and orientation as placed in the scene;
it does not restore the root transform from `g1_reset_pose.json` or choose a spawn
height. Place the robot upright at the desired location while physics is stopped.
Standing joint initialization and the recorded arm targets still apply. Robot
geometry must already have the correct physical size for the new environment.

To stop the robot, inputs, and physics, run `Scripts/Launch/stop.py` in Script
Editor, or run:

```python
import main
main.stop_main()
```

An explicit `main.balance.reset_and_hold()` still restores the recorded root and
joints. That operation is separate from normal startup. Recorded root coordinates
are converted from the recording's `meters_per_unit` when provided, otherwise
centimetres for the original reset file.

If the robot is already running from another working startup, attach only the
DDS receiver instead. This DDS-only launcher does not initialize the robot,
reload `main`, or change physics.

For the DDS-only attachment, open and run this file in Script Editor:

```text
/workspace/Isaac_test/Scripts/Launch/start_dds_input.py
```

Alternatively, after startup has added `Scripts` to Python's import path:

```python
from DDS import g1_command_receiver
g1_command_receiver.start()
```

Expect a warning log beginning `G1 DDS input listening`. Attach the receiver
again after restarting the robot; it detaches when its balance object stops or
is replaced. To detach input without stopping balance:

```python
g1_command_receiver.stop()
```

## Run the sender in a separate host terminal

Use the configured `unitree_sim_env`, which needs `unitree_sdk2py`, CycloneDDS,
and `pynput` (as does Unitree's existing keyboard sender):

```bash
conda activate unitree_sim_env
python ~/g1-isaac-sim/Scripts/send_commands_keyboard.py
```

Holding W/S ramps forward/backward speed, A/D ramps sideways speed, and Z/X
ramps turning speed. The sender matches Unitree's original increments: 0.05
per 20 ms while held, and 0.10 per 20 ms toward zero after release. Direction
changes pass through zero. With opposing keys held, W, A, and Z take priority,
as in the original sender.

Default caps match Unitree: 1.0 m/s forward, 0.6 m/s backward, 0.5 m/s sideways,
and 1.57 rad/s turning. Holding C ramps requested body height down from 0.8 m
to a minimum of 0.3 m; releasing C ramps back to 0.8 m. Q or Ctrl+C exits and
sends a final zero-motion command immediately.

The speed arguments now set the ramp's caps, rather than a fixed held speed.
For example, to retain the forward speed that worked in the custom scene:

```bash
python ~/g1-isaac-sim/Scripts/send_commands_keyboard.py \
  --forward-speed 0.4 --sideways-speed 0.15 --yaw-speed 0.4
```

`pynput` listens to the desktop keyboard while the sender is active; key presses
are not restricted to the simulator viewport. Exit the sender before using those
keys for other desktop work. Run one movement publisher at a time, since the
custom receiver and the original Wholebody simulator share the same topic.

The checked `compose_start_unitree.yaml` uses host networking. For another
container configuration, sender and receiver still need DDS discovery and data
traffic to reach each other. This code does not change Docker networking.

## Command handoff and timeout

The DDS callback only validates and stores the latest message under a lock. It
does not access physics or invoke the controller from the SDK's reader thread.
Isaac Sim's application update callback applies that request to the balance
controller. The existing physics callback continues running the ONNX policy.

If no valid command arrives for 0.5 wall-clock seconds, the receiver requests
zero forward/sideways/yaw speed and retains the last requested height. Balancing
continues. Invalid messages do not refresh that timeout. Pausing clears the
pending command; a fresh message is needed after resuming. Neither the sender
nor receiver clips the policy's final joint-position targets.

This retains the same external path as Unitree:

```text
keyboard -> DDS run-command topic -> simulator receiver
         -> movement command -> ONNX policy -> joint targets -> PhysX
```

## Verification

Run the transport-independent checks from the workspace:

```bash
python tests/check_g1_dds_input.py
```

These use simulated DDS/GUI interfaces to check the wire contract, reader-thread
handoff, latest-command handling, invalid inputs, timeout, pause, cleanup, and
keyboard mappings, acceleration, release, reversal, and speed caps. They do not establish live DDS discovery, desktop keyboard
capture, or physical walking behavior in the GUI.
