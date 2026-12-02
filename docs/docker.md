# Docker setup for Unitree Isaac Lab

## Current status

The rebuilt image `unitree-sim:latest` passed `pip check`, imports the Torch CUDA 12.8 wheels, and detects the NVIDIA GeForce RTX 4070 SUPER. The G1 Dex1 Wholebody task was launched in container `unitree-g1-main`. The Isaac Sim GUI later logged Vulkan GPU allocation errors and became unresponsive; the container is currently stopped.

The verified image was built on 2026-10-23 from `~/unitree_sim_isaaclab/Dockerfile`. The Docker daemon is accessible from Codex; the process has the `docker` supplementary group. The host's Ubuntu 26.04.1 environment and standalone Isaac Sim installation remain separate from the Ubuntu 22.04 container.

The Unitree checkout contains user changes. Preserve them. Its `docker-build.log` is the concise run summary, and `docker-build-logs/` stores each full build, check, and launch log separately.

## Images, containers, and mounts

`unitree-sim:latest` is the Docker image containing the installed software. Docker stores it separately from the Unitree checkout. `unitree-g1-main` is a container created from that image, with its own startup command and mount configuration. Starting the existing container reuses that configuration; it does not rebuild the image.

The previous `unitree-g1-main` container mounted the Unitree `assets/` directory and `sim_main.py` read-only, plus the display and Vulkan resources needed by the GUI. It did not mount `~/g1-isaac-sim`, so Isaac Sim could not save directly into that host folder. The assets mount is read-only intentionally; do not save new scenes there.

For direct scene saves, add a read-write bind mount for the workspace when creating the container, for example:

```text
~/g1-isaac-sim:/workspace/Isaac_test:rw
```

Then save from Isaac Sim to `/workspace/Isaac_test/room.usd`; the file appears on the host in `~/g1-isaac-sim`. Mounts are part of the container's creation configuration, so changing a mount requires recreating the container from the existing image, not rebuilding the image. This is a normal Docker workflow.

Docker Compose keeps the image, startup command, GPU settings, environment variables, and mounts in `compose_start_unitree.yaml`. After changing that configuration, `./launch_unitree_sim.sh start` runs `docker compose up -d`, which recreates the container as needed while reusing the existing image.

The Compose startup command now runs `docker/launch_with_usd_path_fix.py` before launching Isaac Sim. This reapplies the `Ar.ResolvedPath` to string conversion in the installed `omni.usd` crate-file check each time the container starts. It only applies to this Compose launch; a standalone Isaac Sim install or another container launch is unaffected. Save any open scene before recreating the container so the running GUI session is not lost.

## Dependency fixes in the current image

The builder uses Python 3.11 and Isaac Sim 5.1.0. The constraints file pins NumPy 1.26.0, psutil 5.9.8, cryptography 44.0.0, Starlette 0.45.3, packaging 23.0, and wheel 0.45.1.

Isaac Lab 0.54.3 declares Starlette 0.49.1, which conflicts with Isaac Sim 5.1's FastAPI stack. In the cloned Isaac Lab source, the Dockerfile adjusts that metadata pin to 0.45.3; Isaac Lab itself does not import Starlette directly. It also installs the dependencies skipped by `./isaaclab.sh --install none`. The final `pip check` reports `No broken requirements found.`

Torch, torchvision, and torchaudio are aligned at `2.7.0+cu128`, `0.22.0+cu128`, and `2.7.0+cu128`. Isaac Sim requires NumPy 1.26.0, so the Dockerfile also pins PyArrow 18.1.0 from official PyPI. The newer PyArrow wheel from the default package mirror failed at import with NumPy 1.26.0 even though `pip check` passed; the official 18.1.0 wheel imports with the repo's Rerun 0.20.1.

## Run the main G1 scene

The current container was started with the host assets and `sim_main.py` mounted read-only. The host asset tree is 1.7 GB. Do not run `fetch_assets.sh` without inspecting its effects; it can replace existing asset directories.

For a later launch, run from a host terminal with the X11 and Xauthority environment set:

```bash
docker run -d --name unitree-g1-main \
  --gpus all --device /dev/dri:/dev/dri --network host \
  -e DISPLAY="$DISPLAY" -e XAUTHORITY=/tmp/.Xauthority \
  -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json \
  -e OMNI_KIT_ACCEPT_EULA=YES \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$XAUTHORITY:/tmp/.Xauthority:ro" \
  -v /usr/share/vulkan/icd.d:/usr/share/vulkan/icd.d:ro \
  -v ~/unitree_sim_isaaclab/assets:/home/code/unitree_sim_isaaclab/assets:ro \
  -v ~/unitree_sim_isaaclab/sim_main.py:/home/code/unitree_sim_isaaclab/sim_main.py:ro \
  unitree-sim:latest conda run -n unitree_sim_env python \
  /home/code/unitree_sim_isaaclab/sim_main.py \
  --device cpu --enable_cameras \
  --task Isaac-Move-Cylinder-G129-Dex1-Wholebody \
  --robot_type g129 --enable_dex1_dds
```

Check the container and logs with:

```bash
docker ps --filter name=unitree-g1-main
docker logs --tail 100 unitree-g1-main
```

Stop the running scene when finished:

```bash
docker stop unitree-g1-main
```

`OMNI_KIT_ACCEPT_EULA=YES` suppresses the startup prompt after the user has accepted NVIDIA's EULA. Vulkan and X11 need the host ICD directory, `/dev/dri`, display socket, and read-only Xauthority mount shown above.

## Build and check logs

See `~/unitree_sim_isaaclab/docker-build.log` for the summary. Full logs are in `~/unitree_sim_isaaclab/docker-build-logs/`, with one file per build or check run. The verified build is Run 05. It passed `pip check`, CUDA/Torch import checks, and a Vulkan device check with DISPLAY set.

## Remaining project work

The simulator is running the mobile `Isaac-Move-Cylinder-G129-Dex1-Wholebody` task. This confirms the main scene starts; autonomous destination navigation is still to be implemented. The next technical step is to inspect the Wholebody action provider and DDS command format, then build a simple pose-to-velocity waypoint controller before considering obstacle avoidance or GR00T.
