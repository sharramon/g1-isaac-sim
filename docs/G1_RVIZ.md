# View G1 sensors in RViz

## Current topic update — 2026-11-15

The fixed camera now publishes under `/g1/d435/color/` and `/g1/d435/depth/`.
Its optical frames are `g1_d435_rgb_optical` and `g1_d435_depth_optical`.
Optional ZED left/right images publish under `/g1/zed/left/` and
`/g1/zed/right/` only when configured and enabled. There is no ZED depth
publisher yet. See [current sensor data](SENSOR_DATA.md) for the complete map.
The RViz file and delivery checker use the D435 topics; add `--zed` to the
checker only when both ZED streams are enabled. Live delivery remains unverified.

## Current status

On 2026-11-02 the ROS 2 Humble desktop image was downloaded and RViz was started
successfully in the separate `isaac-test-rviz` container. OpenGL initialized.
The sensor ROS graph, frame conversions, native schema field names, and launch
environment have offline checks. Live delivery passed on 2026-11-25: with the
timeline playing, `check_sensor_topics.py --zed` received every topic and all
five sensor frames under `World`. An earlier failure was a paused timeline, not
DDS: the graph's `OnPlaybackTick` only creates publishers while playing.

The existing GUI was launched without its ROS library environment. Save the
scene, close that GUI, and relaunch using `launch_sim.py` before
starting the ROS sensor graph. The launcher now re-executes once with Isaac Sim's
bundled ROS libraries configured, before importing Torch or Kit. This is needed
because changing `LD_LIBRARY_PATH` inside an already-running Python process does
not update the dynamic linker's initial search path. The original GUI has not
been closed or restarted by the assistant.

## 1. Reopen Isaac Sim with ROS support

Save your scene first and close the old Isaac Sim GUI. Leave RViz running.
From the host workspace:

```bash
cd ~/g1-isaac-sim
docker compose -f compose_start_unitree.yaml run --rm isaacsim \
  conda run --no-capture-output -n unitree_sim_env python \
  /workspace/Isaac_test/launch_sim.py --enable_cameras
```

Open your custom scene and start the working robot controller as usual, using
`Scripts/Launch/start_robot.py`. The ROS adapter does not initialize locomotion.
Do not source the system ROS installation into Isaac Sim's Conda environment;
the simulator uses its bundled Python 3.11 ROS libraries. RViz uses the ROS
installation in its own container.

## 2. Start the sensor publishers

In Isaac Sim's Script Editor:

```python
import sys
sys.path.insert(0, "/workspace/Isaac_test/Scripts")

from Sensors import g1_ros2
ros_sensors = g1_ros2.start()
```

This reuses the local sensor readers if already running, or creates them if
needed. It adds ROS optical-frame Xforms and a `/G1SensorROS2` OmniGraph. It
does not reset the robot, move its root, or start/stop its walking controller.
Keep the simulation playing for publication. The old GUI receives a clear
environment error before the ROS bridge is enabled.

The saved equivalent is `Scripts/Launch/start_sensor_ros2.py`; execute it with
its actual filename if using `exec`, as with the other saved launchers.

## 3. Open or reopen RViz

RViz was launched already. To open it again from a host terminal with the desktop
`DISPLAY` and `XAUTHORITY` environment variables set:

```bash
cd ~/g1-isaac-sim
docker compose -f compose_rviz.yaml up -d
```

The configuration is `config/g1_sensors.rviz`. Its fixed frame is **World**,
with a capital W, matching the `/World` parent prim used by the TF publisher.
It enables TF, lidar PointCloud2, an RGB image panel, and a depth image panel.
The depth panel uses normalization to visualize floating-point depth values.
This is a visualization of depth, rather than a colour photograph.

RViz uses simulation time, ROS domain **0**, and Fast DDS over UDP. Host
networking and `config/fastdds_udp.xml` avoid shared-memory transport problems
between containers. The DDS walking-command domain remains **1** and is
independent of these ROS topics. The viewer uses software OpenGL to avoid
requiring another NVIDIA graphics setup; CPU rendering can limit its frame rate.

## Topics and frames

| Topic | Message type | Frame / purpose |
| --- | --- | --- |
| `/g1/d435/color/image_raw` | `sensor_msgs/msg/Image` | `g1_d435_rgb_optical`, RGB |
| `/g1/d435/color/camera_info` | `sensor_msgs/msg/CameraInfo` | RGB simulation intrinsics |
| `/g1/d435/depth/image_rect_raw` | `sensor_msgs/msg/Image` | `g1_d435_depth_optical`, 32FC1 depth in metres |
| `/g1/d435/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Depth simulation intrinsics |
| `/g1/lidar/points` | `sensor_msgs/msg/PointCloud2` | `g1_lidar`, partial scan per rendered frame |
| `/tf` | `tf2_msgs/msg/TFMessage` | World to each sensor frame |
| `/clock` | `rosgraph_msgs/msg/Clock` | Simulation time |

ROS camera optical frames use +Z forward and +Y down. The camera USD prims use
−Z forward and +Y up, so the adapter adds the required 180° rotation about local
X. Lidar retains its sensor coordinate convention. The native TF publisher
handles the scene transforms. Sensor fields of view, ideal depth, and approximate
MID-360 sampling are described in [G1 sensors](G1_SENSORS.md); adding ROS does
not turn them into calibrated hardware models. RGB and depth are not aligned.

Images, camera information, and point clouds use best-effort, volatile QoS;
the RViz configuration matches. Sensor helpers and `/clock` use simulation time
that resets on Stop. Lidar is published per rendered frame to avoid accumulating
an entire moving scan without motion compensation.

## Check actual message delivery

From the host, while Isaac Sim is playing:

```bash
docker compose -f compose_rviz.yaml exec -T rviz bash -lc \
  'source /opt/ros/humble/setup.bash; python3 /workspace/Isaac_test/Scripts/check_sensor_topics.py --seconds 10'
```

The checker subscribes to all seven topics and reports message counts, image
dimensions/encoding, lidar point count, camera focal lengths, publisher counts,
and TF edges. It exits with code 0 only when all topics deliver data with the
expected sensor transforms; code 2 means the delivery check did not pass.
Topic names appearing in discovery alone are not proof of a publisher: the
checker and RViz also create subscriptions for those names.

If there are no messages, inspect Isaac Sim's ROS bridge startup log, Play state,
and the `G1 ROS2` startup messages. If images arrive but the cloud does not, check
RTX lidar output locally with `sensors.read()` and check the RViz PointCloud2
status for a missing transform or incompatible QoS.

To inspect viewer logs:

```bash
docker compose -f compose_rviz.yaml logs --tail 60
```

## Stop and restart

Stop ROS publication before replacing the local sensor readers:

```python
g1_ros2.stop()
```

This removes the owned ROS graph and leaves walking and local sensors active.
To stop local perception afterward, call `g1_sensors.stop()` as documented in
the sensor guide. Start the ROS adapter again after reopening a stage.

To close the RViz container, leaving Isaac Sim alone:

```bash
docker compose -f compose_rviz.yaml stop rviz
```

## Sources

- [Isaac Sim 5.1 ROS library setup](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_ros.html)
- [Publishing camera data](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_camera_publishing.html)
- [RTX lidar and RViz](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_rtx_lidar.html)
