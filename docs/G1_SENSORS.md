# G1 camera and lidar setup

## Current sensor architecture — 2026-11-16

The config and code now distinguish the fixed **D435**, optional swivelling
**ZED Mini stereo pair**, and **MID-360**. Read
[Sensor data and configuration](SENSOR_DATA.md) for the current schema, function
responsibilities, defaults, output names, and topic changes. Schema-3 JSON is
parsed into typed settings; per-behaviour sensor classes implement the shared
protocol, and SensorManager owns startup coordination and scene rollback. See
[the separate class guide](architecture/sensor_classes.html) for implemented source. Open
[the sensor code guide](architecture/g1_sensor.html) for the current implementation.

Default setup enables D435 ideal RGB/depth and the lidar approximation. ZED is
disabled until its mounting frame, local pose, and image mode are supplied.
Left/right ZED images are supported; stereo depth estimation is not implemented.
The configured rates are requests, not enforced acquisition schedules.

The sections below preserve earlier setup notes. Their single-camera layout,
`rgb`/`depth` output keys, and older commands calling `configure(stage)` are
historical. Current offline calls supply the parsed config:
`configure(stage, sensor_config)`. See the current guide for run/check commands.

## Confirmed hardware correction

On 2026-11-14, the user confirmed **Stereolabs ZED Mini Stereo Camera** for RGB
and depth, and **Livox MID-360 3D LiDAR** for point clouds. The earlier D435i
camera assumption below does not describe the intended hardware.

See [Sensor data and configuration](SENSOR_DATA.md) for the confirmed hardware,
differences from the current script, and where to change settings. The camera
script is still D435i-style; it has not been converted into a ZED Mini setup.

## Earlier implementation reference and verification status

Recorded on 2026-11-02 for the G1 Inspire asset used in this project.

The original implementation assumed these two physical sensor assemblies.
The D435i specifications are retained here to explain the unchanged script,
not as the current hardware specification:

- **RealSense D435i RGB-D camera:** a colour imager plus stereo infrared imagers
  that produce a depth image. The `i` model also includes an IMU. RGB and depth
  are different outputs of this assembly, rather than two separate head modules.
- **Livox MID-360 lidar:** a separate laser scanner producing a 3D point cloud.
  It also includes an IMU. It is not the depth camera's depth output.

| Hardware reference | Manufacturer specification |
| --- | --- |
| D435i colour field of view | Approximately 69° horizontal × 42° vertical |
| D435i depth field of view, HD 16:9 | Approximately 87° horizontal × 58° vertical |
| D435i depth field of view, VGA 4:3 | Approximately 75° horizontal × 62° vertical |
| D435i stereo baseline | 50 mm |
| MID-360 field of view | 360° horizontal; −7° to +52° vertical |
| MID-360 quoted detection range | 40 m at 10% reflectivity; 70 m at 80% reflectivity |
| MID-360 close-proximity blind zone | 0.1 m |
| MID-360 nominal point rate and frame rate | 200,000 points/s, first return; 10 Hz typical |

These specifications are references for simulation, not calibration of a
particular physical G1. The exact installed hardware can depend on the robot
variant. See the manufacturer links below. The simulation settings in the next
section intentionally simplify these devices.

**Current implementation status:** the setup scripts have been created, and
three offline USD checks passed on both the host and the running container.
Placement was also checked against the actual source robot USD. The setup has
not been executed through the live GUI by the assistant; live RGB/depth frames,
lidar returns, and possible obstruction by the robot housing remain unverified.
ROS 2/RViz publishing is now implemented separately in `g1_ros2.py`; see
[RViz setup and current delivery status](G1_RVIZ.md). End-to-end sensor delivery
still awaits running the adapter in a GUI launched with ROS libraries configured.

## What this adds

`Scripts/Sensors/g1_sensors.py` places two camera prims and an RTX lidar under the
existing G1 mounting links. It attaches render products and CPU data readers.
It does not start or reset physics, move the robot, change its inertia or gains,
or replace the working walking controller.

| Output | Attachment under `/World/G1_Robot` | Configuration |
| --- | --- | --- |
| RGB | `d435_link/g1_rgb` | 640 × 360, 69° horizontal field of view |
| Depth | `d435_link/g1_depth` | 640 × 360, 87° horizontal field of view, ideal depth |
| Lidar | `mid360_link/g1_lidar` | RTX, 360° horizontal, −7° to +52° vertical, 10 Hz nominal scan, 0.1–40 m |

Camera acquisition follows the application's rendering cadence. There is no
separate fixed 30 Hz camera scheduler. The lidar emits a nominal 200,000 rays/s
with 50 uniform vertical channels and 400 azimuth positions per scan. Actual
rendering performance can limit data delivery.

## Run in the existing GUI

Open the custom scene containing `/World/G1_Robot`. Use your normal robot startup
if you also want walking. The existing container already launches with
`--enable_cameras`.

In **Window → Script Editor**, run:

```python
import sys

scripts = "/workspace/Isaac_test/Scripts"
if scripts not in sys.path:
    sys.path.insert(0, scripts)

from Sensors import g1_sensors
sensors = g1_sensors.start()
```

The `/workspace` path is inside the current container. The corresponding host
path is `~/g1-isaac-sim/Scripts`. For an alternative robot path,
pass it to `start(robot_path="/World/MyRobot")`.

After Play and several rendered frames, run this separately:

```python
frames = sensors.read()
print("RGBA:", frames["rgb"].shape)
print("Depth:", frames["depth"].shape)
print("Lidar keys:", frames["lidar"].keys())
points = frames["lidar"].get("data")
print("Lidar XYZ shape:", getattr(points, "shape", None))
```

Depth values from the Replicator distance annotator are in metres, including in
centimetre scenes. Do not multiply them by `metersPerUnit` again. Empty data
immediately after creation can mean rendering has not advanced yet.
Use the viewport camera selector to look through `g1_rgb`.

For a saved launcher, execute `Scripts/Launch/setup_sensors.py` with its filename:

```python
from pathlib import Path

path = Path("/workspace/Isaac_test/Scripts/Launch/setup_sensors.py")
exec(compile(path.read_text(), str(path), "exec"), {"__file__": str(path)})
```

Running setup again replaces its readers and reuses its three sensor prims.
Opening another stage detaches the readers. To stop perception alone:

```python
g1_sensors.stop()
```

This leaves the placed prims in the stage. Normal scene Save persists their
configuration; run setup again after reopening to attach runtime data readers.
It does not automatically save changes to the scene or source robot asset.

## Placement and units

The inspected source asset is:

```text
/home/code/unitree_sim_isaaclab/assets/robots/g1-29dof_wholebody_inspire/g1_29dof_with_inspire_rev_1_0.usd
```

That is the container path. On the host, replace
`/home/code/unitree_sim_isaaclab` with
`~/unitree_sim_isaaclab`.

The inspected Unitree Inspire USD has fixed-joint links named `d435_link` and
`mid360_link`, but no functioning camera or lidar prims. Their existing transforms
define the attachments. The camera's optical direction follows `d435_link` +X;
its image up follows that link's +Z. This matches the optical orientation used
by Unitree's task camera configuration, including the existing downward tilt.
The lidar inherits its mounting link orientation.

The source asset's authored mounting origins, relative to its robot root in the
default pose, are approximately:

| Link | Position in metres (X, Y, Z) | Rotation about local Y in the source pose |
| --- | --- | --- |
| `d435_link` | (0.05366, 0.01753, 0.47387) | Approximately +48°, pointing +X downward |
| `mid360_link` | (−0.00368, 0.00003, 0.46018) | Approximately +2.3° |

These are observations from the USD, not measurements of physical hardware.
The script attaches to the links instead of hardcoding these world positions,
so the sensors follow robot placement and torso motion.

Both sensors are placed at their link origins. These are asset mounting frames,
not verified physical optical centres. The setup deliberately makes no guessed
millimetre corrections. It supports metre and centimetre stages, cancels uniform
import scale on the new sensor prims, and converts camera length attributes to
stage units. It leaves all robot transforms intact. RTX schema attributes ending
in `M` already use metres.

## Fidelity and ROS 2

This is a navigation/perception starting configuration, not a calibrated hardware
replica. RGB and depth share the mounting origin, have different fields of view,
and are not pixel-aligned. Depth comes from rendered geometry; it does not model
stereo matching, the 50 mm stereo baseline, IR projection, missing pixels, sensor
noise, or the D435i IMU. Vertical camera fields of view follow square pixels and
the selected 16:9 aspect ratio; nominal hardware values can differ.

The lidar uses uniform rotary sampling with the MID-360's coverage limits. It
does not reproduce Livox's non-repetitive scan pattern, precise reflectivity/range
behaviour, or onboard IMU. The 40 m maximum is the manufacturer's quoted range
at 10% reflectivity; their 70 m figure applies to 80% reflectivity.

This script provides in-process arrays. The separate `g1_ros2.py` adapter adds
ROS 2 images, simulation camera information, point clouds, transforms, and clock.
See [RViz setup](G1_RVIZ.md) for startup and validation. Camera information is
derived from the simulated optics, rather than physical-device calibration.

## Sources

- [Unitree task camera configuration](https://github.com/unitreerobotics/unitree_sim_isaaclab/blob/main/tasks/common_config/camera_configs.py)
- [RealSense D400 datasheet, including D435i](https://www.intelrealsense.com/wp-content/uploads/2023/07/Intel-RealSense-D400-Series-Datasheet-July-2023.pdf)
- [Livox MID-360 specifications](https://www.livoxtech.com/mid-360/specs)
- [Isaac Sim 5.1 RTX lidar API](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_rtx_lidar.html)

## Validation

Offline tests check real USD schemas, optical direction, metre/centimetre
placement equivalence, unchanged root transforms, repeat setup, and emitter
array consistency. Existing sensor prims must carry the setup marker and pass
`IsA()` against the explicitly mapped USD schema (`Camera` for RGB/depth,
registered `OmniLidar` for lidar). Checks also cover rejection without scene
changes when marked objects have the wrong schema or a camera lacks the marker.
Each entry in `sensor_definitions` keeps its path and expected schema together;
the existing `paths` return value is derived from these records for the readers.
On this host:

```bash
env LD_LIBRARY_PATH=~/miniforge3/envs/unitree_sim_env/lib/python3.11/site-packages/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin:~/miniforge3/envs/unitree_sim_env/lib \
  ~/miniforge3/envs/unitree_sim_env/bin/python tests/check_g1_sensors.py
```

Placement was also checked against the actual source Inspire robot USD in both
stage units. Live RTX rendering and unobstructed views still require checking
inside the running GUI; these offline checks do not verify GPU sensor output.

## Next checks

1. Run the setup in the open custom scene and confirm the three attachment paths.
2. Check the RGB viewport for correct direction and an unobstructed image.
3. Read the depth array and lidar XYZ data after several rendered frames.
4. Check known distances against a visible object, especially in a centimetre
   scene. Do not reconvert depth annotator values that already use metres.
5. Verify the ROS 2 adapter's images, camera information, point clouds, TF frames,
   and simulation clock using [the RViz delivery check](G1_RVIZ.md). The adapter
   remains separate from the existing DDS walking-command path.
