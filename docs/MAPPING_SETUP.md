# Mapping Setup

How to run the mappers against the sim: OctoMap (plumbing test) and nvblox (the map we use). Plan and decisions: [MAPPING_PLAN.md](MAPPING_PLAN.md). Picture of the containers and checks: [temp_diagrams/mapping_setup_so_far.html](temp_diagrams/mapping_setup_so_far.html).

## The pattern

Every mapper here follows the same three steps. No code connects the parts; they meet on the ROS 2 network.

1. Start a container on the sim's ROS 2 network: `--network host`, `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, and `FASTRTPS_DEFAULT_PROFILES_FILE` pointing at a copy of `config/fastdds_udp.xml`.
2. Run the mapper node, and tell it which topic to read (a remap), which frame to build in (`World`), and to use sim time.
3. In RViz, add a display for the topic the mapper publishes.

The mapper reads the lidar's pose from `/tf` by itself, so no pose node is needed while we use the sim's true pose.

## Before either mapper

1. Start Isaac Sim and run `Scripts/Launch/start_all.py` in the Script Editor, once per Isaac Sim session. Wait for `START ALL: ready`. To stop, run `Scripts/Launch/stop_all.py`; a second `start_all` in the same session is not reliable yet, so restart Isaac Sim for a clean start.
2. For OctoMap, start our usual RViz: `docker compose -f compose_rviz.yaml up`. nvblox's compose file brings its own RViz.

## OctoMap (plumbing test, passed 2026-11-26)

### 1. Run OctoMap

Run this on the host, from this repo. It makes a throwaway container (`--rm`), installs OctoMap into it, and starts it on the lidar.

```bash
cd ~/g1-isaac-sim
docker run --rm -it --name octomap --network host \
  -e ROS_DOMAIN_ID=0 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/w/config/fastdds_udp.xml -v $PWD:/w:ro \
  osrf/ros:humble-desktop bash -lc '
    apt-get update -qq && apt-get install -y -qq ros-humble-octomap-server >/dev/null &&
    source /opt/ros/humble/setup.bash &&
    ros2 run octomap_server octomap_server_node --ros-args \
      -r cloud_in:=/g1/lidar/points -p frame_id:=World -p resolution:=0.1 \
      -p sensor_model.max_range:=15.0 -p use_sim_time:=true'
```

| Part | Why |
|---|---|
| `--network host` and the three `-e` | join the sim's ROS 2 network |
| `-v $PWD:/w:ro` | lets the container read `config/fastdds_udp.xml` |
| `apt-get install ros-humble-octomap-server` | runs every time, because `--rm` deletes the container on stop |
| `-r cloud_in:=/g1/lidar/points` | OctoMap reads a topic named `cloud_in`; point it at our lidar |
| `frame_id:=World` | build the map fixed to the world, not the robot |
| `resolution:=0.1` | 10 cm cubes |
| `sensor_model.max_range:=15.0` | ignore hits further than 15 m |
| `use_sim_time:=true` | use the sim's `/clock`, so scan and `/tf` times match |

### 2. Show the cubes in RViz

Add → By display type → **MarkerArray** → set Topic to `/occupied_cells_vis_array`. Keep Fixed Frame `World`.

The message is one `CUBE_LIST` marker per cube size: `frame_id`, `scale` (cube size), `color`, and `points` (cube centres). OctoMap resends the whole map after every scan, and RViz replaces the old marker with the new one. If OctoMap stops, RViz keeps showing the last map.

### 3. Check

Walk and turn with `send_commands_keyboard.py`. Pass: cubes sit on the walls and stay sharp while turning. Smearing while turning means a frame or clock problem. Some walls show as two cube layers when they fall on a cell boundary; that is normal for occupancy cubes.

Stop with Ctrl+C. Nothing is left behind.

## nvblox

### Run (one command, tested 2026-11-28)

Start Isaac Sim and run `start_all.py` first. Then, on the host, from this repo:

```bash
docker compose -f compose_mapping.yaml up -d      # converter, nvblox, RViz
docker compose -f compose_mapping.yaml down       # stop all three (run on its own)
docker compose -f compose_mapping.yaml logs -f nvblox   # watch one of them
```

Restart nvblox (`docker compose -f compose_mapping.yaml restart nvblox`) to clear the map, and restart the converter and nvblox after Isaac Sim restarts (sim time jumps back to 0). The first time, build the image (about 30 s once the base image exists): `docker compose -f compose_mapping.yaml build`.

```text
/g1/lidar/points ─► lidar_organizer ─► /g1/lidar/organized ─► nvblox ─► /nvblox_node/mesh ─► nvblox_rviz
 (half-turn slices)  (one grid per turn,      (50 × 400)          ▲
                      deskewed via /tf)                      /tf, /clock
```

| Container | Runs | Notes |
|---|---|---|
| `isaac-test-lidar-organizer` | `tools/lidar_organizer/node.py` | full-turn grid; see below |
| `isaac-test-nvblox` | `tools/lidar_organizer/run_nvblox.py` → `nvblox_node` | GPU; settings from `config/nvblox.yaml` plus the lidar geometry from `g1_sensors.json` |
| `isaac-test-nvblox-rviz` | `rviz2 -d config/nvblox.rviz` | draws on the CPU (see "RViz notes") |

All three use the image `isaac-test/mapping:humble` (`tools/mapping/Dockerfile`: NVIDIA's Isaac ROS dev image plus `ros-humble-isaac-ros-nvblox`), run as your user, and read the repo read-only. No `export`, `xhost` or manual RViz setup is needed.

### The converter

nvblox treats a lidar scan as a depth image, so it needs an organised cloud (`height` × `width` grid). Our sim lidar is unorganised (`height: 1`) and sends half-turn slices. `tools/lidar_organizer/node.py`:

- sends **one grid per full turn** (every `1 / nominal_scan_hz` = 100 ms of sim time), not one per slice. nvblox treats each message as a full turn, so half-turn slices erased each other's side (a ~120° wedge behind the robot never mapped);
- deskews older slices into the newest slice's lidar frame through `/tf`, so a moving robot doesn't smear the turn. A turn with a missing transform is skipped with a warning.

No lidar numbers are in the code. Rows = `vertical_channels`, columns = `reports_per_second` ÷ `nominal_scan_hz`, angles = `elevation_deg` (all `config/g1_sensors.json` → `mid360`). `config/lidar_organizer.json` names the sensor, topics, `fixed_frame`, `tf_timeout_s` and the nvblox settings file.

### nvblox settings and why

In `config/nvblox.yaml`, except the last group, which `run_nvblox.py` adds from the sensor config:

| Setting | Value | Why |
|---|---|---|
| `global_frame` | `World` | build the map fixed to the world |
| `use_lidar`, `use_depth`, `use_color` | true, false, false | lidar only for now |
| `voxel_size` | 0.05 | 5 cm; fine near the robot. Beyond ~3.3 m our beam rings are too far apart to fill 5 cm voxels (see below) |
| `map_clearing_frame_id`, `map_clearing_radius_m` | `g1_lidar`, 50 | default deletes everything beyond 5 m around `base_link` (a frame we don't have) once a second |
| `static_mapper.lidar_projective_integrator_max_integration_distance_m` | 20 | default 10 m |
| `static_mapper.exclude_last_view_from_decay` | true | no decay within the lidar's range, so the head-pillar shadows and the body blind spot keep what was seen from elsewhere. Things that leave in view are still removed by carving (tested 2026-11-28) |
| `pointcloud` remap, `lidar_width`, `lidar_height`, `use_non_equal_vertical_fov_lidar_params`, `min_angle_below_zero_elevation_rad`, `max_angle_above_zero_elevation_rad` | `/g1/lidar/organized`, 400, 50, true, 0.1222, 0.9076 | from `lidar_organizer.json` and `g1_sensors.json`; must match the converter's grid, or nvblox rejects the cloud |

Other defaults: `mapping_type` `static_tsdf`, `update_mesh_rate_hz` 5, truncation 4 voxels, `max_weight` 5, `kInverseSquareWeight`, decay 0.95 at 5 Hz (only outside the lidar's range, given the setting above). The lidar's between-beam interpolation thresholds are compiled in, not ROS parameters.

### How the map behaves

- **Fill:** each voxel keeps a weighted average of signed distances; the mesh is drawn where the sign changes. Explainer: [temp_diagrams/tsdf_carving.html](temp_diagrams/tsdf_carving.html).
- **Carving:** when a beam now passes where something was, those voxels are voted free; a removed object disappears within a scan or two.
- **Blind spots (permanent, also on the real G1):** no data within ~1 m of the robot (the steepest beam points 52° down from 1.3 m), and two head pillars at about ±40–50° block all beams (partial from ±30° to ±60°). Pillar hits are under the 0.1 m minimum range, so they give no points. These areas fill only from other poses, and are kept by the decay setting above.
- **Range:** the 5 cm mesh reaches about 3.3 m. Further out, the beam rings are ~20 cm apart and between-ring floor voxels are wrongly carved. Partly a sim artifact: the real MID-360's non-repeating pattern fills those gaps over time. A coarser far tier (a second nvblox at 10 cm) is an open option.
- **Self hits:** about 2–3% of points in front are under 1 m, likely the robot's hands. Watch for them in the mesh; the converter could drop points inside the robot's body.

### First-time setup of the base image (done 2026-11-27)

`tools/mapping/Dockerfile` builds on `isaac_ros_dev-x86_64`, which NVIDIA's scripts build once:

1. On the host: `sudo apt-get install -y docker-buildx`.
2. Clone the build scripts:
   ```bash
   mkdir -p ~/workspaces/isaac_ros-dev/src && cd ~/workspaces/isaac_ros-dev/src
   git clone -b release-3.2 https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_common.git
   ```
3. Build the image by starting the dev container once (41 steps, about 6 GB download, 55 GB image, about 40 min):
   ```bash
   cd ~/workspaces/isaac_ros-dev && ./src/isaac_ros_common/scripts/run_dev.sh
   ```

### Manual route (debugging only)

The dev container from step 3 is handy for trying things by hand. It starts with `--rm`, so anything installed in it is lost when its first shell closes; inside it:

```bash
sudo apt update && sudo apt-get install -y ros-humble-isaac-ros-nvblox
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=/workspaces/isaac_ros-dev/fastdds_udp.xml   # every shell
ros2 daemon stop
```

`~/workspaces/isaac_ros-dev` on the host is `/workspaces/isaac_ros-dev` inside; copy `config/fastdds_udp.xml` and the converter there. To skip the `export` in every shell, put the three as `-e NAME=value` lines in `~/.isaac_ros_dev-dockerargs`; `run_dev.sh` adds them when it creates the container. Stop the compose stack first, or two converters and two nvblox nodes collide on the same topics.

### RViz notes

1. **No window** (`Authorization required ... could not connect to display :0`): on a Wayland desktop the screen's cookie is `$XAUTHORITY` (`/run/user/1000/.mutter-Xwaylandauth.*`), not `~/.Xauthority`. The compose file mounts `$XAUTHORITY`. In the dev container (which mounts `~/.Xauthority`), run `xhost +SI:localuser:$(whoami)` on the host once per login instead.
2. **Crash about 3 s after start** (`Aborted (core dumped)`): the backtrace ends in `libGLX_nvidia` when the first frame is shown; NVIDIA OpenGL through Xwayland in a container. `QT_X11_NO_MITSHM`, `__GL_SYNC_TO_VBLANK=0` and `QT_XCB_GL_INTEGRATION=xcb_egl` did not help. Fix: draw on the CPU (`__GLX_VENDOR_LIBRARY_NAME=mesa LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1`), set in the compose file. nvblox itself still runs on the GPU.

**To try later (not tested):** log in with "Ubuntu on Xorg" (login screen → your name → gear icon, bottom right). That removes Xwayland from the chain, the usual fix for NVIDIA OpenGL crashes, and might let RViz draw on the GPU. Test by removing the three variables from the `nvblox_rviz` service.

## The map on the Quest 3 (built 2026-11-28, not yet tried in the headset)

```text
nvblox ─► mesh_packer ─► /g1/map/blocks ─► sim_neck_agent ═map═► neck_hub ═map═► Quest page
                          (changed blocks, 1 Hz)      ╚═map_pose (from /tf, 30 Hz)═╝   (life-size, see-through)
```

### Start

1. Isaac Sim + `start_all.py` (as above).
2. On the host, from this repo:
   ```bash
   docker compose -f compose_neck_hub.yaml up -d          # the PC hub + Quest page (tools/neck_hub)
   docker compose -f compose_sim_neck_agent.yaml up -d    # the sim robot's side of the link
   docker compose -f compose_mapping.yaml up -d           # converter, nvblox, mesh_packer, RViz
   ```
   Or all three at once: `./quest_map.sh up` (also `down`, `restart`, `ps`). After changing packer code, only `docker compose -f compose_mapping.yaml restart mesh_packer` is needed.
3. In the Quest browser: `https://<PC address>:8443` (the hub's log prints it; today `https://<pc-ip>:8443`). Enter AR, look straight ahead, press **A** or **X**.

The robot then stands where you stood, facing where you faced, and the map's floor is your real floor. Press A / X again to re-anchor. **Click a thumbstick** to cycle the map: fill + edges → edges only → off; the toast shows triangles drawn / in the map and the frame rate.

### Without the sim

`https://<PC address>:8443/?map=snapshot` draws a saved map (`~/.local/share/g1-neck-hub/map_snapshot.bin`). Make a new one while the mapping stack runs:

```bash
docker run --rm --network host --user 1000:1000 -e HOME=/tmp -e ROS_DOMAIN_ID=0 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/w/config/fastdds_udp.xml -v $PWD:/w:ro -v $HOME/.local/share/g1-neck-hub:/state \
  isaac-test/mapping:humble bash -lc 'source /opt/ros/humble/setup.bash && python3 /w/tools/mesh_packer/dump_mesh.py /state/map_snapshot.bin'
```

### Cost knobs (page URL)

| Parameter | Default | Effect |
|---|---|---|
| `maxtris` | 300000 | triangles drawn per eye, nearest 3.2 m chunks first |
| `fade` | none | metres where the map starts fading and is gone, e.g. `6,9` |

Each frame draws the chosen chunks twice per eye (depth, then colour): ~21 chunks for the current map, so ~84 draw calls. The Quest's real frame rate is unknown until tried; start with the defaults and read the toast.

### Checks without a headset

| Check | Command | Result 2026-11-28 |
|---|---|---|
| hub has the map | `curl -s http://127.0.0.1:8444/status` → `map` | 729 blocks, 76.7k triangles |
| a client gets it | `docker run --rm --network host -v $PWD:/w:ro isaac-test/sim-neck-agent:humble python3 /w/tools/neck_hub/tools/fake_quest.py --seconds 20` | 728 blocks, 76,720 triangles (same as the hub); pose 28.8 Hz |
| page decoder agrees | `tests/check_quest_map.js --stream` on `fake_quest.py --save` output | same blocks and triangles, 21 chunks |
| shaders draw | `tests/render_check/run.sh MAP_FILE OUT_DIR` (headless Chromium, Mesa) | no GL error, all triangles drawn; screenshots in `OUT_DIR` |

Steady stream from the packer with the robot standing: ~100 KiB/s (nvblox re-meshes blocks with vertices in a new order; the packer compares them order-free, rounded to `change_threshold_m`).

### Files

| Part | Where |
|---|---|
| byte format (one definition) | `tools/neck_hub/neck_server/map_blocks.py`; page copy `tools/neck_hub/web/map_blocks.js`; spec in `tools/neck_hub/protocol/protocol.md` → "Map" |
| packer | `tools/mesh_packer/` (`tracker.py` = what changed), `config/mesh_packer.json` |
| robot side | `tools/sim_neck_agent/sim_neck_agent.py` (`--map-frame World --robot-frame g1_lidar --pose-hz 30`) |
| hub | `tools/neck_hub/` (copied from the desktop `neck` branch: `UPSTREAM.md`), `compose_neck_hub.yaml`; certificate and view settings in `~/.local/share/g1-neck-hub` |
| page | `tools/neck_hub/web/`: `map_math.js` (placement), `mesh_renderer.js` (drawing), `main.js` |
