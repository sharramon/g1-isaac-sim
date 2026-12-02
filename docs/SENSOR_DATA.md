# Sensor data and configuration

## Device layout

The project now distinguishes three physical devices:

| Device | Config entry | Sensor class | Current outputs |
| --- | --- | --- | --- |
| Fixed RealSense D435 | `sensors.front_d435` | `RgbDepthSensor` | `d435_rgb`, `d435_depth` |
| Swivelling ZED Mini | `sensors.swivel_zed` | `StereoRgbSensor` | `zed_left`, `zed_right` when enabled |
| Livox MID-360 | `sensors.mid360` | `RotaryLidarSensor` | `lidar` |

The D435 is the published G1 hardware reference; the earlier D435i assumption
was not confirmation of the actual camera model. The ZED is an additional
camera, not a replacement on `d435_link`. Its mounting geometry is guessed, not
measured: see [Mount positions on the robot](#mount-positions-on-the-robot).

## Code responsibilities

The implemented layout separates JSON interpretation, sensor behaviour, and runtime coordination:

| File in `Scripts/Sensors/` | Responsibility |
| --- | --- |
| `sensor_config.py` | Read schema-3 JSON into frozen settings dataclasses; no USD or Isaac imports. |
| `sensor.py` | `Sensor` protocol and resolved `SensorOutput` record. |
| `rgb_depth_sensor.py` | Ideal RGB and renderer-provided depth behaviour. |
| `stereo_rgb_sensor.py` | Two RGB eyes with configured baseline and rig pose. |
| `rotary_lidar_sensor.py` | Uniform rotary lidar coverage approximation. |
| `sensor_readers.py` | Shared render-product/annotator acquisition, reads, and release. |
| `sensor_usd.py` | Shared geometry, camera authoring, and `SceneTransaction`. |
| `sensor_manager.py` | Typed class registry, validation, startup loops, and reverse-order cleanup. |
| `g1_sensors.py` | Small GUI entry points: `start()`, `stop()`, and scene-only `configure()`. |
| `g1_ros2.py` | Native ROS graph and optical frames using typed output metadata. |

The parser selects a function by `simulation_mode`. The manager selects a sensor
class by the resulting settings type. Classes receive typed settings rather than
raw JSON dictionaries, so JSON nesting is confined to the parser. Hardware model
names and instance IDs do not select code paths. Another compatible camera can
use the same class with another config entry and unique output identities.

`Sensor` is a Python protocol, not a shared implementation superclass. Concrete
classes provide `validate()`, `start()`, `read()`, and `close()`. They compose
`SensorReaders` and reuse USD helper functions. Static type checking can verify
compatibility; the protocol does not enforce itself at runtime.

## Startup, failure, and shutdown

`g1_sensors.start()` parses config and validates every device before stopping
existing readers. Validation checks units, Z-up, the robot, existing mounts,
inherited scale, available USD schemas, and destination ownership/type. The
manager rejects duplicate output names and duplicate/overlapping output paths.

The manager opens `SceneTransaction`, then starts each device, recording the
attempt before calling its `start()`. Each device authors prims and attaches its
readers. If any step fails, the manager closes attempted devices in reverse order,
including the partially started device. It attempts all releases and adds cleanup
failures as notes on the original startup error. Failed reader handles remain
available for retry; `g1_sensors.stop()` retries retained cleanup handles.

Scene edits are isolated in one managed anonymous USD session sublayer. Failed
startup restores its previous contents or removes a newly created layer. This
preserves root-layer data and prior owned sensor opinions without deleting
pre-existing objects. Successful setup reuses the same layer across restarts.
This is explicit rollback, not an atomic transaction across GPU resources.

Normal `stop()` releases readers and the stage-event subscription while retaining
successful sensor prims in the session. Nothing is saved to a scene file. A failed
restart restores scene opinions but does not automatically restart the old readers,
which were already stopped after preflight. Setup does not move the robot, start
physics, alter walking, or create a swivel mechanism.

For scene-only setup, pass parsed settings to
`g1_sensors.configure(stage, sensor_config)`. It calls the same manager with
`attach_readers=False` and returns named USD paths. Device classes support this
keyword to allow offline placement/rollback checks without rendering.

Open [the class guide](architecture/sensor_classes.html) for implemented class source and
[the sensor flow guide](architecture/g1_sensor.html) for the entry-point sequence and script map.

## Configuration file

[`config/g1_sensors.json`](../config/g1_sensors.json) uses `schema_version: 3`.
All devices are named entries under `sensors`: `front_d435`, `swivel_zed`, and
`mid360`. The parser and runtime now consume this format.
Numeric settings belong in this file; creation and coordinate-conversion logic
belong in `Scripts/Sensors/`.

Each camera has `enabled`, `simulation_mode`, `mount_link`, `local_pose`,
`active_mode`, `supported_modes`, and `optics` settings. The camera mode pairs
image width/height with requested output rate. The names such as
`1280x720_60fps` are our identifiers, not SDK enums. The four ZED modes listed in
its datasheet are retained. The D435 includes two shared RGB/depth modes from
the extracted USB 3 tables: 640 × 360 at 30 FPS and 1280 × 720 at 30 FPS.

Each device also declares its `outputs` by behaviour-specific roles: `rgb`/`depth`,
`left`/`right`, or `points`. Each output has a stable `name` and child `prim_name`,
plus optional `ros_topic` and `camera_info_topic` fields. Sensor classes ignore
transport details; the ROS adapter consumes those fields. Set no ROS topic for
local-only acquisition. Output names and destination paths must be unique;
publishing duplicate ROS topics is rejected by the graph builder.

The default D435 mode is 640 × 360 at 30 FPS. This retains the previous image
size while making the choice explicit. Both the USD lens aspect ratio and the
render-product resolution now use the selected mode.

`output_rate_hz` records a requested acquisition rate. A fixed-rate rendering or
publication scheduler is not implemented: acquisition and publication still
follow application rendering/playback cadence. Saving a JSON edit does not
update already-running sensors; restart setup to apply it.

## Mount positions on the robot

Recorded 2026-11-23. Positions are in metres, +X forward, +Y left, +Z up.

### Robot links (read from the sim's G1 model)

Read from `unitree_sim_isaaclab/assets/robots/g1-29dof-inspire-base-fix-usd/g1_29dof_with_inspire_rev_1_0.usd`, relative to `pelvis`. The head is rigidly part of `torso_link`.

| Link | Position | Rotation (wxyz) | Sensor on it |
| --- | --- | --- | --- |
| `torso_link` | (-0.0040, 0.0000, 0.0440) | identity | mount for the ZED neck (planned) |
| `d435_link` | (0.0537, 0.0175, 0.4739) | (0.915, 0, 0.404, 0): about 48° pitched down | D435: prims `g1_rgb`, `g1_depth` |
| `mid360_link` | (-0.0037, 0.0000, 0.4602) | (1.000, 0, 0.020, 0): about 2° | MID-360: prim `g1_lidar` |

The D435 and the MID-360 use `local_pose: null`, so each sits exactly at its link's origin. `mount_pose_verified` is still `false` for both.

### ZED Mini neck (fitted by eye in the sim, not measured)

The neck is the TWIST2 2-DoF neck (yaw, then pitch, two Dynamixel servos) with a ZED Mini on top. It is not part of Unitree's model, and no public model or CAD assembly gives its geometry. The first guesses came from the user's description of the real robot. On 2026-11-24 the user adjusted them by eye against the robot model in the sim, giving these values. Each Xform's translation is relative to its parent:

| Xform | Parent | Local translation | Relative to `torso_link` |
| --- | --- | --- | --- |
| `neck_yaw` (vertical axis, rotate-Z) | `torso_link` | (0.10, 0, 0.44) | (0.10, 0, 0.44) |
| `neck_pitch` (left-right axis, rotate-Y) | `neck_yaw` | (0, 0, 0.03) | (0.10, 0, 0.47) |
| `zed_link`: ZED centre (midpoint between the lenses), no rotation | `neck_pitch` | (0, 0, 0.03) | (0.10, 0, 0.50) |

The ZED sits 3 cm above the pitch axis, so the lenses are about 6 cm above the yaw base. Values are saved in `Scenes/full_warehouse.usd`; check them against the real robot.

- ZED Mini body: 124.5 × 30.5 × 26.5 mm, 63 mm between lenses (Stereolabs datasheet; check against the device).
- Neck angles: radians from the neck's centre; yaw positive = look left, pitch positive = look up. The robot reports its limits in its `hello`, for example yaw [-1.77, 2.01] and pitch [0.0, 1.15]. The TWIST2 code comments give about ±70° yaw and ±60° pitch for their build.
- Only the yaw axis's horizontal position matters; its height doesn't change the view. The ZED centre matters most.
- Replace these with measurements at the robot: lidar centre → yaw pivot → pitch axis → ZED centre.

To place a fixed ZED at the neck's centre position, set in `config/g1_sensors.json` under `swivel_zed`:

```json
"mount_link": "torso_link",
"local_pose": { "translation_m": [0.10, 0.0, 0.50], "rotation_wxyz": [1.0, 0.0, 0.0, 0.0] },
"active_mode": "1280x720_60fps",
"enabled": true
```

A moving neck is planned as two nested Xforms (`neck_yaw`, then `neck_pitch`) under `torso_link`, with a `zed_link` Xform under `neck_pitch` as the camera's mount (`"mount_link": "zed_link"`, `"local_pose": null`). A script sets their rotations from the same yaw/pitch packet the robot receives. There are no physics joints, so the robot's balance is unaffected.

## D435 approximation

The fixed camera uses `d435_link`. A null `local_pose` retains the mount origin
and the existing optical-axis conversion. This is not a measured physical
optical-center calibration, and `mount_pose_verified` remains false.

RGB and depth have separate ideal pinhole optics, with horizontal FOVs of 69°
and 87°. Vertical aperture is derived from image aspect ratio, so this is a
FOV-based approximation rather than a full rectified calibration. The RGB
4 mm virtual focal length preserves the old projection scale; it is not a claim
about the physical D435 RGB lens. The depth focal length reference is 1.93 mm
for the D430 imager. `intrinsics: null` records that calibrated intrinsics have
not been supplied.

Depth is renderer-provided image-plane distance in metres. The IR imagers,
projector, stereo matching, noise, and missing-depth behavior are not simulated.
The depth mode sets the near clipping reference to 0.15 m at 640 × 360 or
0.28 m at 1280 × 720. The configured 20 m far clipping distance is a simulation
limit, not a claim of reliable D435 sensing range.

### Depth realism: open question (recorded 2026-11-24)

The real D435 measures depth by IR stereo: two IR cameras about 50 mm apart
and an IR dot projector, with matching done on the chip. It also has a separate
RGB camera about 15 mm to the side. The sim reads perfect depth from the
renderer instead. `g1_depth` is a camera prim only because the depth annotator
needs a viewpoint and lens. This is the usual practice in robot simulators.
Isaac Sim's own RealSense D455 asset is believed to work the same way (not
checked: the asset is on NVIDIA's asset server).

Differences from the real sensor that matter downstream:

| | Real D435 | Sim |
| --- | --- | --- |
| Errors | noise grows with distance squared; holes on shiny, transparent, dark or far surfaces; edge artifacts | none |
| Usable range | about 0.2–10 m | 0.15–20 m clip, no degradation |
| Depth vs RGB position | about 15 mm apart | both at `d435_link` |
| ROS depth format | `16UC1`, millimetres | float32, metres |

Plan, in order of cost. Go to the next step only when the previous one isn't enough:

1. **Format:** decide in step 5 (first ROS output) whether the sim publishes
   16-bit millimetres like the real driver, or consumers accept both.
2. **Noise model:** distance-dependent noise, random holes and mm quantisation
   on the ideal depth. Add when mapping starts, since mapping is the first code
   whose results depend on depth quality.
3. **Material-aware holes:** drop depth where segmentation says a pixel is
   shiny or transparent. Add when grasping starts; this fakes the IR failures
   that break grasps.
4. **Full active-stereo simulation:** projector pattern, two IR renders and a
   stereo matcher (for example NVIDIA VPI or OpenCV SGBM), as in SAPIEN/ManiSkill's
   active light sensor. Not built into Isaac Sim; a project of its own. Only if
   sim-trained grasping fails on real objects because of artifacts steps 2–3
   don't reproduce.

Whatever is added belongs in `RgbDepthSensor`, which owns how depth is made,
so ROS, mapping and other consumers don't change. If grasping uses the hand
cameras (`left_hand_camera_base_link` and so on), the head D435's depth
quality matters less for it.

## ZED stereo pair and swivel

The ZED entry is **disabled by default**. Its mount, local pose, and active mode
remain unset. Enabling it requires selecting an existing mounting link and
explicitly describing the rig pose and image mode. Setup rejects a missing
swivel link before authoring the other sensors. It does not silently attach
ZED to the D435 mount or create a guessed physical mounting position.

`local_pose`, when supplied, has this structure:

```json
{
  "translation_m": [0.0, 0.0, 0.0],
  "rotation_wxyz": [1.0, 0.0, 0.0, 0.0]
}
```

The zero/identity values above are only appropriate if the chosen mounting frame
already defines the intended rig centre and orientation. Device coordinates are
+X forward, +Y left, and +Z up. Translation is in metres; rotation must be a unit
quaternion. Scale and stage-unit conversion are handled in Python.

Both eyes attach beneath that existing frame, with 63 mm separation around the
rig centre. Rotating the frame moves both eyes together. The user must create
and control the actual swivel joint/frame separately.

The pair uses the configured 3.06 mm focal length and 102° horizontal FOV with
identical resolution and orientation. This is a datasheet-based ideal pinhole
approximation: the maximum lens FOV is not calibrated rectified FOV for every
image mode. Vertical FOV is derived from aspect ratio and need not equal the
published 57°. The cameras render 0.1–200 m (`rgb_clipping_range_m`), like the
D435 colour camera. `depth_range_m` (0.1–15 m) records the real ZED Mini's depth
limit for a future stereo depth estimator; it is not used for rendering. (Until
2026-11-24 it was wrongly used as the cameras' clipping, cutting the images at 15 m.)

`simulation_mode: "stereo_rgb"` produces **two colour images only**. There is
no ZED stereo depth estimator or ZED depth topic yet. A separate stereo processor
would consume the left/right images and calibration to estimate depth. The
code rejects unimplemented simulation modes instead of presenting ideal depth
as a stereo result.

## MID-360 approximation

Lidar uses `mid360_link` and the existing rotary approximation. Range, scan/report
rates, emitter count, noise-related settings, and elevation limits come from
JSON. All emitter arrays use the configured channel count; no arrays retain a
hardcoded 50 after the config is read.

The default is nominally 200,000 emitted rays/s, 10 Hz scans, 0.1–40 m range,
and elevations from −7° to +52°. This does not reproduce Livox non-repetitive
sampling, reflectivity/elevation-dependent detection range, or its IMU.
Configured rays are not guaranteed detected/output point counts.

## Outputs and ROS topics

`SensorManager.read()` returns a dictionary keyed by enabled output names:
RGBA uint8 images for `d435_rgb` / `zed_left` / `zed_right`, floating-point
image-plane distances in metres for `d435_depth`, and the lidar annotator
dictionary with XYZ data under `lidar`.

[`Scripts/Sensors/g1_ros2.py`](../Scripts/Sensors/g1_ros2.py) uses named render
products instead of relying on a fixed list order. It creates optical frames
and camera-information publishers for enabled camera outputs, plus TF and clock.
Its graph builder reads topic names from the parsed output settings; there is
no fixed per-model topic registry. When the adapter is started, changed active
settings cause it to restart its local streams.

| Output | ROS topic |
| --- | --- |
| D435 RGB | `/g1/d435/color/image_raw` |
| D435 depth | `/g1/d435/depth/image_rect_raw` |
| ZED left, when enabled | `/g1/zed/left/image_raw` |
| ZED right, when enabled | `/g1/zed/right/image_raw` |
| MID-360 | `/g1/lidar/points` |

Each image group also has a `camera_info` topic. Camera frame IDs are
`g1_d435_rgb_optical`, `g1_d435_depth_optical`, `g1_zed_left_optical`, and
`g1_zed_right_optical`. The lidar frame remains `g1_lidar`.
The existing RViz file now points to the D435 topics. The delivery checker uses
them by default; pass `--zed` when the optional pair is enabled.

Changing these topics affects consumers of the earlier `/g1/camera/...` topics.
The perception outputs are still separate from the DDS walking-command loop.

## Verification and references

Offline checks cover pure config parsing without USD, multiple instances of one
sensor class, partial reader failure, reverse cleanup, cleanup retry, restoration
of previous scene opinions, metre/centimetre placement, repeated setup, collision
rejection, config-driven lidar arrays, device-specific render resolutions,
ZED baseline and mounting-frame rotation, ROS frames, and installed graph-input
schemas. They do not establish live GPU image/point-cloud output, stereo depth
accuracy, or delivery to RViz. Those checks remain pending.

The parser check runs with ordinary Python:

```bash
python tests/check_sensor_config.py
```

Run USD checks from the workspace with the configured host environment:

```bash
env LD_LIBRARY_PATH=~/miniforge3/envs/unitree_sim_env/lib/python3.11/site-packages/isaacsim/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311/bin:~/miniforge3/envs/unitree_sim_env/lib \
  ~/miniforge3/envs/unitree_sim_env/bin/python tests/check_g1_sensors.py
```

Use the same environment with `tests/check_sensor_lifecycle.py` for failure and
rollback checks, and `tests/check_g1_sensor_ros2.py` for ROS graph checks. These paths refer to this host's environment, not a portable installation
requirement.

Hardware references (vendor PDFs, not redistributed here; download them from the vendors):

- Stereolabs ZED Mini datasheet, page 3.
- Intel RealSense D400 series datasheet, PDF pages 5, 8, 10–12, and 18. D435-specific
  columns and D430 imager references are distinct from other devices on shared tables.
- Livox Mid-360 user manual.

Manufacturer references:
[Stereolabs camera calibration](https://docs.stereolabs.com/docs/development/zed-sdk/modules/camera/camera-calibration),
[Stereolabs depth generation](https://support.stereolabs.com/articles/6815914373-how-does-the-zed-3d-perception-work),
and [Livox specifications](https://www.livoxtech.com/mid-360/specs).
