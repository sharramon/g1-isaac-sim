# g1-isaac-sim

A simulated Unitree G1 humanoid in Isaac Sim 5.1, used to build and test the robot's
perception and teleoperation stack before it runs on the real robot: sensors, ROS 2 topics,
LiDAR odometry, live 3D mapping, and streaming the map and stereo video to a Quest 3 headset.

## What's here

| Area | Where | Status |
|---|---|---|
| Sensors: Livox MID-360 LiDAR, RealSense D435 RGB-D, ZED Mini stereo on a 2-servo neck | `Scripts/Sensors/`, `config/g1_sensors.json` | Publishing on ROS 2 (Humble), viewable in RViz |
| Robot control: whole-body balance policy, keyboard and DDS command input, hang/release for tests | `Scripts/Control/`, `Scripts/DDS/`, `Scripts/Launch/` | Working in sim |
| Camera neck: sim neck driven from ROS 2 or the keyboard, mirroring the real robot's neck agent | `Scripts/Neck/`, `tools/sim_neck_agent/` | Working in sim |
| LiDAR odometry: FAST-LIO2 and KISS-ICP evaluated on recorded sim runs | `experiments/odom/` | FAST-LIO2 about 0.4 % drift after a gyro-bias start-up fix (see its README) |
| Mapping: nvblox TSDF mesh from the sim LiDAR | `tools/lidar_organizer/`, `compose_mapping.yaml` | Working |
| Map + video to the headset: mesh blocks packed and sent through the neck hub to a WebXR page on the Quest | `tools/mesh_packer/`, `tools/neck_hub/`, `quest_map.sh` | Working |

## Requirements

- Ubuntu with an NVIDIA RTX GPU, Docker and the NVIDIA Container Toolkit
- The [unitree_sim_isaaclab](https://github.com/unitreerobotics/unitree_sim_isaaclab) image built as
  `unitree-sim:latest` and its robot assets fetched (not included here). See [docs/docker.md](docs/docker.md).
- ROS 2 Humble containers are pulled by the compose files.
- Optional: a Meta Quest 3 on the same network for the headset view.

## Quick start

```bash
export UNITREE_SIM_DIR=~/unitree_sim_isaaclab   # your unitree_sim_isaaclab checkout
./launch_unitree_sim.sh start                   # Isaac Sim with the G1 scene
```

Then in Isaac Sim's Script Editor run `Scripts/Launch/start_all.py` and wait for
`START ALL: ready`. RViz: `docker compose -f compose_rviz.yaml up`. Mapping and the Quest
view: [docs/MAPPING_SETUP.md](docs/MAPPING_SETUP.md).

## Docs

- [docs/MAPPING_SETUP.md](docs/MAPPING_SETUP.md): run the mappers and the Quest map
- [docs/SENSOR_DATA.md](docs/SENSOR_DATA.md): sensor config schema and topics
- [docs/DDS_TOPIC_MAP.md](docs/DDS_TOPIC_MAP.md): Unitree DDS topics used by the sim
- [docs/WHOLEBODY_CONTROLLER.md](docs/WHOLEBODY_CONTROLLER.md): the balance policy
- [experiments/odom/README.md](experiments/odom/README.md): odometry results
- `docs/architecture/`: HTML explainer pages (open in a browser)

Paths in the docs assume this repo is cloned to `~/g1-isaac-sim`, and addresses like
`<pc-ip>` and `<robot-ip>` stand for your own machines.

## Third-party assets

The G1 robot model comes from Unitree's `unitree_sim_isaaclab` and the warehouse scene
references NVIDIA's Omniverse sample assets by URL; neither is redistributed here. Sensor
datasheets are available from Stereolabs, Intel RealSense and Livox.

## License

[MIT](LICENSE) for the code and docs in this repo. Third-party assets and dependencies keep
their own licenses.
