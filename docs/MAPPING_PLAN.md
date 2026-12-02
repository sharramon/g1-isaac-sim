# Mapping Plan

Decision record and progress log for the room-mesh pipeline: robot sensors to a live, low-resolution 3D mesh shown around the operator in the Quest 3. Architecture diagrams: [architecture/mapping_architecture.html](architecture/mapping_architecture.html). Order of work: [architecture/roadmap_sim_to_robot.html](architecture/roadmap_sim_to_robot.html). How to run the mappers: [MAPPING_SETUP.md](MAPPING_SETUP.md).

## Goal

Give the operator a sense of the space around the robot. A room mesh, similar to the Quest or HoloLens scene mesh, fills in as the robot's sensors see more, and is drawn around the user in the Quest page.

Requirements:

- Mesh updates reach the Quest within 1 s of the sensors seeing a change. Faster is welcome; real-time per frame is not required.
- Drift is kept low by lidar-inertial odometry.
- The map only needs to be accurate around the robot (a local map). A globally consistent building map is not required.
- The same Quest page and PC hub work with Isaac Sim and the real G1.

## Status

**Order (2026-11-26):** non-mapping work first, mapping last: neck → Quest (`sim_neck_agent`, roadmap lane B) → step 6 (odometry) → step 6b (port rehearsal, with lidar and pose topics) → steps 1–5 (mapping and the Quest map). Step numbers are kept as IDs, not as the order.

| Step | Goal | Status |
|---|---|---|
| 0 | Sensors visible and correct in the sim; `read()` data checked; ROS 2 delivery verified live | ROS 2 delivery verified live 2026-11-25 (all topics, RViz). `read()` checks and timestamps (sensor Phase 3) still open. Guide: [sensor_checks.html](architecture/sensor_checks.html) |
| 1 | Quest page draws one static sim lidar scan from a file (axes, scale, frame rate) | Built 2026-11-28 as a saved nvblox mesh instead (`?map=snapshot`); checked in headless Chromium, **not yet in the headset** |
| 2 | Voxels in the sim using the true pose (revised: OctoMap first, then nvblox; numpy only as fallback) | Plumbing passed 2026-11-26: `octomap_server` on lidar + `/tf`, cubes on the walls and sharp while turning. nvblox installed 2026-11-27 in the Isaac ROS 3.2 dev container; it receives `/g1/lidar/points` (≈23 Hz). Done 2026-11-28: nvblox meshes the full circle from the lidar with the true pose; one command, `compose_mapping.yaml`. Settings and behaviour: [MAPPING_SETUP.md](MAPPING_SETUP.md). Known limits: 5 cm mesh reaches ~3.3 m; permanent blind spots (body, head pillars). Commands: [MAPPING_SETUP.md](MAPPING_SETUP.md). Guide: [mapping_in_sim.html](architecture/mapping_in_sim.html) |
| 3 | Blocks to the Quest through the PC hub's new map channel; replay recorded scans | Built 2026-11-28: packer → `map` / `map_pose` channels → hub cache → page, life-size, translucent fill + edges. End to end checked with a fake Quest (same 728 blocks / 76.7k triangles); **not yet in the headset**. [MAPPING_SETUP.md](MAPPING_SETUP.md) → "The map on the Quest 3" |
| 4 | Marching cubes per block (mesh-looking result from the same grid) | Done by nvblox |
| 5 | nvblox on the PC with lidar and D435 depth, still using the true pose | Not started |
| 6 | Add an IMU class and per-point lidar time to the sim; run FAST-LIO2 and compare with the true pose | Feasibility run 2026-11-26 (headless, unattended): FAST-LIO2 about 0.4 % drift on sim walks with sensor noise, **after** starting its gyro bias at 0; as shipped it diverged (start-up assumes the robot is still). KISS-ICP fallback: 5–18 %. Not yet: IMU class in `Scripts/Sensors`, long paths with big turns, real MID-360 bag. Results: [experiments/odom/README.md](../experiments/odom/README.md), [odometry_in_sim.html](architecture/odometry_in_sim.html) |
| 6b | Rehearse the port: the sim plays the robot on its own ROS domain, map topics cross a second zenoh bridge pair, control gap measured | Not started. Done before mapping, so lidar and pose topics stand in for map topics |
| 7 | Real robot: drivers and FAST-LIO2 on the Jetson, nvblox on the PC | Not started |

## Decision log

| Date | Decision | Reason |
|---|---|---|
| 2026-11-22 | Final map is a TSDF room mesh, not occupancy cubes; cubes are only a stepping stone | Cubes draw whole cells and look thick. A TSDF surface sits at the interpolated zero crossing, a few cm accurate at 10 cm cells |
| 2026-11-22 | Build the mesh next to the sensors (PC or Jetson) and send changed mesh blocks to the Quest; do not reconstruct on the Quest | The Quest page is a WebXR browser page; Lasertag-style on-headset fusion needs native GPU compute. Robot-side meshing also fuses the lidar easily and can be built in the sim first |
| 2026-11-22 | FAST-LIO2 (or a similar lidar-inertial odometry) runs on the Jetson | It needs an unbroken lidar and IMU stream, which Wi-Fi can't guarantee; the robot needs its own pose anyway |
| 2026-11-22 | nvblox starts on the PC and may move to the Jetson later | Matches the sim setup, bigger GPU, easier debugging. Move it if Wi-Fi bandwidth or reliability becomes the limit |
| 2026-11-22 | Every hand-off between pieces is a ROS 2 topic | Moving nvblox between machines is then a deployment change, not a code change |
| 2026-11-22 | Mesh blocks reach the Quest on a new reliable binary data channel through `neck_server`; robot pose is sent often, blocks about once a second | The video track is lossy and frame-based; a map must arrive exactly and changes in pieces |
| 2026-11-22 | Keep a local map around the robot | FAST-LIO2 has no loop closure; local accuracy is what the operator needs |
| 2026-11-22 | Develop in the sim with the true pose first | Separates mapping and rendering bugs from odometry bugs; gives a ground truth to measure FAST-LIO2 against |
| 2026-11-22 | Build a chunked geometry mesh first; labelled walls and floors (plane fitting) are an optional later layer computed from it | Planes alone drop clutter, which is what the robot bumps into. Simplification keeps flat walls cheap, and a local map keeps the chunk count small (~50 for 20 m × 20 m) |
| 2026-11-22 | Plane labelling and mesh texturing are future extensions, out of scope for the core pipeline | The core pipeline is already complex; both build on a working mesh and need no rework of it |
| 2026-11-22 | Rehearse the port in the sim (step 6b) before the real robot | Network problems are cheap to find alone; on hardware they mix with driver, calibration and clock problems |
| 2026-11-22 | Keep the zenoh control tunnel as it is; add a second bridge pair for mapping, not a rebuild | The tunnel is measured working. Tune bridge config (QUIC, priorities, ros2dds) before any rewrite |
| 2026-11-22 | Publish the sim true pose in the same topic, type and frames FAST-LIO2 uses | Step 6 then swaps the pose source without touching the map or the Quest |
| 2026-11-22 | Borrow Lasertag's tuning ideas, not its code | 10 cm voxels, ±0.2 m truncation band, 3.2 m chunks, noise deadband, change threshold, decimation, free-space carving. Its code is Unity-native |
| 2026-11-26 | Do everything except mapping first (neck → Quest, then odometry, then the port rehearsal); mapping is the last stretch | Mapping uses the true pose in the sim, so it doesn't wait for odometry. Finishing the rest first lets mapping get full focus. Odometry is the biggest open risk (no IMU class, no per-point lidar time yet), so it is found early |
| 2026-11-26 | Two accuracy tiers in one map: lidar gives cm-level surroundings; D435 depth gives sub-cm within ~0.3–1.5 m, with per-voxel confidence and finer voxels near the robot. Lidar sub-cm close by (flat surfaces, averaged) is a bonus to measure on real data, not relied on | MID-360 points are ~2 cm noisy and don't average down on small objects or edges; depth noise is ~1 mm at 0.5 m and ~4 mm at 1 m (estimate). A guarantee needs an error budget, a check against known objects, and the map flagging what it isn't sure of |
| 2026-11-26 | Mesh budget ~100k triangles on the Quest. Build in now: per-block triangle counts, a nearest-first budget picker in the sender, and detail by distance (fine box ~2 cm, 10 cm within ~5 m, 40 cm to 10 m: ~90k estimated for a 20 × 20 m local map; render range a setting, and ±20 m would need ~80 cm or nothing beyond 10 m). Decimation and simple walls come later and only make blocks cheaper | Estimates assume ~3.5 m² of surface per m² of floor (shelf-heavy warehouse; to be measured). Full detail would be ~360k (most of it the room, not the fine box); the Quest also draws the video. One budget point means later savings slot in without changing the pipeline |
| 2026-11-26 | Use existing tools first: OctoMap (`octomap_server`) in RViz to test plumbing (topics, frames, pose-at-scan-time); then nvblox for the TSDF mesh from lidar + depth. Our own numpy mapper only if nvblox falls short (e.g. the 2 cm fine box). We write only the mock-drift node and, in chunk 3, the budget + Quest layer | Lidar + pose → voxels/mesh is a solved problem; both tools read `/tf` directly, so no pose node is needed yet. Isaac Sim's occupancy-map tool gives a geometry ground truth to check against |
| 2026-11-26 | nvblox in two steps: first depth-only (D435), then the lidar through a small converter node that gathers the sim's slices into a 10 Hz scan and bins them by angle into an organised grid (e.g. 1800 × 64, MID-360 range −7°/+52°, empty cells NaN), matching nvblox's `lidar_width` / `lidar_height` / non-equal vertical FOV settings | nvblox turns lidar into a depth image and rejects clouds that don't match its lidar settings; our sim lidar (and the MID-360) is unorganised, `height: 1`. The converter follows from how nvblox works (one similar case found: a Unitree Go2 lidar run with fixed grid settings); no published MID-360 + nvblox setup was found, so it is **unproven** for our lidar: test it in the sim, and if walls come out patchy, use a mapper that takes unorganised points (e.g. VDBFusion) for the lidar tier. Depth-only first proves the install and mesh without it |
| 2026-11-27 | Converter sends one grid per full turn (100 ms from `nominal_scan_hz`), with older slices deskewed into the newest slice's lidar frame through `/tf`; not one grid per slice | Tested in the sim: nvblox treats each message as a full turn, so half-turn slices erased each other's side (a ~120° wedge behind the robot never mapped). Full turns filled all directions. Deskewing keeps a turning robot from smearing the merged turn |
| 2026-11-27 | Stay on the TSDF mesh route (not voxel cubes on the Quest) | Accurate walls and floors are wanted; the gap was an input-format bug, not a mesh problem. nvblox can still publish voxels if step 3 measurements favour them |
| 2026-11-28 | One 5 cm nvblox map for now; no decay within the lidar's range (`exclude_last_view_from_decay`) | Decay at its default erased the head-pillar shadows and the body blind spot within ~30 s of standing still; turning decay off everywhere would keep things that leave out of view. Things that leave in view are removed by carving (tested). A second, coarser far tier (10 cm) stays an option if range matters |
| 2026-11-28 | Mapping runs as one compose stack (`compose_mapping.yaml`, image `isaac-test/mapping:humble` = Isaac ROS dev image + nvblox) | The dev container's `--rm` lost the nvblox install on every restart, and each shell needed exports and RViz workarounds |
| 2026-11-28 | All mapping and Quest work happens in this repo (`g1-isaac-sim`) first: `neck_server` and the Quest page are copied in from the desktop repo's `neck` branch and changed here; the desktop repos are not touched | This is the experimental repo. The copies will drift from the desktop `neck` branch; bringing the map to the real teleop system later is a separate merge |
| 2026-11-28 | Map wire format: 0.4 m nvblox blocks, 16-bit positions from the block centre, 16-bit triangle indices, no normals or colours; changed blocks once a second, compared order-free at 1 cm | ~2 MB/s raw from nvblox → ~100 KiB/s steady. Normals are rebuilt in the shader from screen derivatives |
| 2026-11-28 | The hub keeps the newest copy of every block and paces the Quest by the channel's buffer | A Quest that joins late gets the whole map; a slow link gets the newest map, not a backlog |
| 2026-11-28 | Quest drawing: 3.2 m chunks, depth pre-pass then blended colour, edges fade by 5 m, map fades 6–9 m, nearest chunks first up to 100k triangles (URL knobs) | Few draw calls (~84 per frame now); only the nearest surface shows, so walls don't stack; dense 5 cm edges far away looked like noise |
| 2026-11-29 | nvblox keeps only a local map: clearing radius 10 m = integration distance 10 m. The packer keeps the meshes of blocks nvblox frees beyond 9 m from the robot (`keep_beyond_m`), so the hub and Quest hold the whole map as mesh; blocks seen again replace the kept copy | At 50 m / 20 m nvblox ran the 12 GB GPU (shared with Isaac Sim) out of memory at ~55k blocks and crashed. The radius is nvblox's own memory cap (no block-count limit exists); a mesh block is far smaller than its TSDF block and air blocks have none. Memory per block still to measure on a walk, then tune the radius |
| 2026-11-28 | Quest map: life-size around the operator, anchored to the robot's pose (robot at the user, robot forward = user forward at recenter); fill + edges with a translucent fill so passthrough stays visible. A dollhouse copy comes later | It's for real navigation. Wireframe alone is confusing. A dollhouse wants a full reconstruction, which needs a map that doesn't decay out of range (a second, no-decay map or a saved map); deferred |

## Future extensions

Not part of the core pipeline. Start only after step 7 works.

- **Walls and floors:** fit planes (for example RANSAC) to the mesh or point cloud. Floor = large low horizontal plane, walls = large vertical planes. Useful for a cleaner look, tiny data, or labels for navigation. Background: [room_mesh_lasertag.html](temp_diagrams/room_mesh_lasertag.html).
- **Mesh colour:** per-vertex colour from the D435 (nvblox colour layer) first, then project the live ZED video onto the mesh in the Quest shader using the camera pose at each frame. Baked texture images are high effort for a mesh that keeps changing; skip. Background: [mesh_texturing.html](temp_diagrams/mesh_texturing.html).

## Open questions

- Does the G1's Jetson model and software version support Isaac ROS (nvblox)?
- Where does each real sensor plug in (MID-360 on the robot's Ethernet, D435 and ZED by USB to which computer)?
- Switch the sim's ROS 2 middleware from Fast DDS to Cyclone to match the robot stack? Isaac Sim ships `rmw_cyclonedds_cpp`; `Scripts/ROS2/ros2_environment.py:23` only sets a default.
- Which ROS domain should the sim use, so its `/tf` and `/clock` never reach the robot through the zenoh bridge? Or use the bridge's allow and deny filters?
- Mapping topics (pose, points, shrunk depth, about 5 MB/s) cross the tunnel on a **separate link**: a second bridge pair on its own ROS domain and port (for example `-d 2`, `tcp/…:7448`), not a second endpoint on the existing bridge. Recommended, not yet decided. Check that the two bridges on one host can't find each other through zenoh scouting (disable multicast scouting or give each a different `--scope`), or domain-0 topics leak into the mapping domain. Also: keep `zenoh-bridge-dds` or move to `zenoh-bridge-ros2dds`; check that `/tf_static` arrives. Measure the control gap with `monitor_lowstate.py` while mapping data flows.
- How does the room mesh share the Quest view with the stereo video: robot's-eye view, a dollhouse view, or both?
- Publish the neck angle (from `neck_state`, 20 Hz, with the robot's timestamp) as ROS `/tf` neck joints, so mapping can use the ZED on the moving neck. Where: on the Jetson in `neck_agent`, or on the PC in `neck_server`?
- Message format for map blocks on the data channel (vertex and index layout, compression, block IDs).
- Real-robot clock sync across the Jetson, internal PC, MID-360 and D435. The sim shares simulation time.
- Phase 3 of the sensor refactor (timestamps): use simulation time, the same clock as `/clock`?
- Real robot: how does FAST-LIO2 start without learning a fake gyro bias from the balancing sway? Start it while the G1 is still, or patch its start-up to begin with zero (or calibrated) bias? (Found 2026-11-26, `experiments/odom/README.md`.)

## Notes for the teleop control link

- The control tunnel stays on TCP for now: it is measured at ~1050 Hz with a ~6 ms worst gap. UDP would suit high-rate control (newest message wins), but zenoh's UDP links are best-effort, and the SDK service calls (`rt/api/sport/*`, `rt/api/motion_switcher/*`) need reliable delivery. Revisit only if the measured gap gets worse; QUIC (reliable, no cross-stream blocking) is the more likely upgrade. Belongs to the teleop repos, not this one.

## Related

- Sensor class refactor: [SENSOR_REFACTOR.md](SENSOR_REFACTOR.md)
- Teleop repos (external): `G1_teleoperation_desktop` branch `neck` (PC hub and Quest page), `G1_teleoperation_robot` branch `developer` (`neck/` on the Jetson)
