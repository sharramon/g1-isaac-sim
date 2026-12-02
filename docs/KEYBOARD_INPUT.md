# Keyboard input for the custom G1 scene

## Run inside Isaac Sim

Start the robot using the working startup first. The verified centimetre-scene
startup is saved in `Scripts/Launch/start_robot.py`; it also attaches DDS input.
Starting local keyboard input below replaces that DDS input source. The input
module does not reload the controller or change physics properties.

Run this in the Script Editor while the initialized robot is playing or paused:

```python
from Control import g1_input
g1_input.start()
```

Click the viewport and hold W/S for forward/backward, A/D for left/right, and
Q/E for turning left/right. Release the keys to request zero movement. Escape
disconnects input and requests standing; the balance policy continues running.
Do not run another keyboard snippet at the same time: both would write commands.

Default requested speeds are 0.15 m/s forward/backward, 0.10 m/s sideways, and
0.30 rad/s turning. Requested body height is 0.8 m. These command units remain SI
even when the USD stage uses centimetres. Configure them when attaching input:

```python
g1_input.start(forward_speed=0.2, sideways_speed=0.1, yaw_speed=0.3)
g1_input.stop()  # Disconnect input and request zero movement.
```

The input reads the GUI keyboard each application update. Pausing requests zero
movement; held keys are read again after resuming. Input disconnects when its
balance object stops, is replaced, or loses its physics handle. Attach input
again after restarting the robot. This is a GUI script, not an external terminal
program: running it with a separate Python interpreter cannot access the robot
objects already initialized in Isaac Sim.

## Separate scripts and separate processes

A different Python file executed inside the same Isaac Sim process can call
`main.balance.set_command()` directly. No DDS is required in that case.

A script launched in a separate terminal is a different process and requires a
communication link plus a receiver inside Isaac Sim. DDS is one option; ROS 2,
sockets, and shared memory are other options. Importing `main` in that separate
process does not connect to the running simulator.

The external Unitree checkout uses this path:

```text
send_commands_keyboard.py
  -> DDS domain 1, topic rt/run_command/cmd
  -> String_ containing "[forward, sideways, yaw_rate, height]"
  -> dds/commands_dds.py: RunCommandDDS
  -> shared command storage
  -> action_provider/action_provider_wh_dds.py: DDSRLActionProvider
  -> ONNX policy
  -> joint targets and physics
```

The original sender publishes commands approximately every 0.01 seconds. The
Wholebody provider reads them when building its observations and evaluates the
policy once per four physics steps.

The custom scene now has a compatible receiver in
`Scripts/DDS/g1_command_receiver.py` and a separate-process sender in
`Scripts/send_commands_keyboard.py`. Follow [DDS movement input](DDS_INPUT.md)
to connect them. The sender updates at 50 Hz and matches the original Unitree
keyboard ramp and default caps; speed arguments can lower those caps. The
domain, topic, message type, field order, and command units match Unitree.
The old `Scripts/DDS/dds_receiver.py` remains a ping
test and is not the movement receiver.

For the later ROS 2/RViz workflow, a `/cmd_vel` subscriber can map
`Twist.linear.x`, `Twist.linear.y`, and `Twist.angular.z` to `forward`, `sideways`,
and `yaw_rate`, while retaining the desired body height. It should pass requests
to the simulator thread for application and request zero velocity when commands
stop arriving. Sensor publication and TF are separate from this command input.

## Validation

The module can be syntax checked and exercised with simulated GUI/input objects
outside Isaac Sim. Actual keyboard focus, GUI device input, and walking behavior
still require an interactive check in the running simulator.
