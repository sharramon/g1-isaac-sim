# Odometry experiments (chunk 4)

How far FAST-LIO2 gets on the sim robot, run unattended on 2026-11-26.
Page with the diagrams: [docs/architecture/odometry_in_sim.html](../../docs/architecture/odometry_in_sim.html).

## Answer

**FAST-LIO2 works on the sim, about 0.4 % drift, but only after one fix: it must not
estimate its gyro bias while the robot is swaying.** As shipped, it diverged (kilometres
of error) on every run longer than about 15 s.

| Run (true path) | FAST-LIO2 as shipped | FAST-LIO2, gyro bias starts at 0 | same + sensor noise | KISS-ICP (no IMU), with noise |
|---|---|---|---|---|
| `line1`: 4.4 m straight, 14 s | 6.8 cm (1.6 %) | 4.3 cm (1.0 %) | – | – |
| `square1`: 14.5 m, 44 s (walked straight: see below) | diverged | 6.2 cm (0.43 %) | **5.8 cm (0.40 %)** | 0.81 m (5.5 %) |
| `arcs1`: tight left then right loops, 26 s, about 7.7 m | diverged | 3.6 cm (0.47 %) | **3.6 cm (0.46 %)** | 1.41 m (18 %) |

Error = position error at the end of the run, after lining up both start poses. Heading
error with the fix stayed under 0.1 degrees. Noise: lidar range 2 cm; gyro 0.005 rad/s plus
an unknown constant bias of 0.01 rad/s; accelerometer 0.05 m/s² plus 0.05 m/s² bias
(pessimistic for the MID-360's IMU). FAST-LIO2 estimated the bias itself while running.

## Why it diverged

FAST-LIO2 assumes it starts **still**. In `src/IMU_Processing.hpp` it averages its first
10+ IMU samples (about 0.1 s) and takes that mean as gravity and as the **gyro bias**
(`init_state.bg = mean_gyr`). The G1's balance policy never stands still: the torso sways at
0.4–1.2 rad/s even when "standing". So FAST-LIO2 learns a large fake gyro bias, its
rotation estimate drifts, scans stop matching ("No Effective Points!"), and it integrates
the IMU alone until it runs away. The 14 s line survived by luck.

Checked: the computed IMU matches the true pose (gyro error 0.02 rad/s, no time offset),
and the data has no gaps, so the problem is the start-up assumption, not the data.

| Start-up variant (patched build, env vars) | Long walk | Arcs |
|---|---|---|
| upstream: mean of ~10 samples | diverged | diverged |
| `FASTLIO_INIT_COUNT=400`: average 2 s | 0.29 % | failed: 37 m (the average was real motion) |
| `FASTLIO_ZERO_BG=1`: gyro bias starts at 0, estimated online | 0.43 % | 0.47 % |

**Hang test** (2026-11-26). `Scripts/Launch/hang_robot.py` (balance off, `Scripts/Control/g1_hang.py` pins the
pelvis) and `Scripts/Launch/release_robot.py` (balance on). Pinning the pelvis doesn't make the lidar still at once:
the torso swings on its waist joints, then settles (under 0.05 rad/s). Releasing gives a short jolt (~2 rad/s)
because `balance.start()` resets the joints to the stand pose; FAST-LIO2 copes.

| Run | Unpatched FAST-LIO2 | Error |
|---|---|---|
| `square_hang`: hang from the start, ~4 s | starts with the hang (torso swinging ~2 s) | diverged (9 km) |
| | starts 2.2 s in (`prepare_bag.py --skip 2.2`) | 5.2 cm / 11.6 m (0.45 %); noise 0.36 % |
| `square_hang2`: balance 2.7 s → hang 4 s → release | starts while balancing | diverged (14 km) |
| | starts ~1 s into the hang (`--skip 3.6`) | **2.6 cm / 15 m (0.17 %); noise 3.4 cm (0.22 %)** |

So a still start works with no patch, once the swing has stopped (~1 s from standing, ~2 s from start-up).

**For the real robot:** the same start-up problem will happen if FAST-LIO2 starts while
the G1 is balancing. Options, best first:
1. start FAST-LIO2 while the robot is still (before standing up, or while it is damped or on its stand);
2. start with the gyro bias at 0 (or a calibrated value) and let FAST-LIO2 refine it. Shown
   above to cope with an unknown 0.01 rad/s bias. Needs the two-line patch in
   `fastlio_patched/Dockerfile`.
Averaging longer is not reliable: it fails if the robot is moving during the window.

## The other worries, answered

| Worry | Answer |
|---|---|
| No per-point lidar time | **Not a problem.** The sim lidar sends small slices; giving every point its slice's time is enough. A finer azimuth-based time made it *worse* (heading error up to 5 degrees), so the simple version stays. |
| No IMU in the sim | Isaac's IMU sensor prim would not create headless (`IsaacSensorCreateImuSensor` returned an invalid prim). `sim_record.py` computes an ideal IMU from the lidar mount's rigid body at 200 Hz instead; checked against the true pose. |
| Sim too clean | Added noise (above): FAST-LIO2 unchanged; KISS-ICP got worse. |
| Fallback if FAST-LIO2 fails | KISS-ICP never diverged: 5–18 % drift. Usable as a fallback, far worse than FAST-LIO2. |

## Limits of these tests

- The walking policy turns on the spot (`arcs1` loops are about 0.7 m across) and barely turns
  at small yaw commands: the "square" route walked straight. No long path with large turns yet.
- One scene (the warehouse), one aisle; no long featureless corridor tested.
- Headless rendering is slower than the GUI: lidar slices arrive at ~24 Hz instead of ~66 Hz.
- The real test is still a recorded **real** MID-360 bag (`docs/architecture/odometry_in_sim.html`).

## Things found along the way

- `Scenes/full_warehouse.usd` (committed) still contains ROS-setup leftovers: `over` specs on
  `g1_rgb`, `g1_depth`, `zed_left`, `zed_right` with optical frames, the `G1_*` render products and
  the `/G1SensorROS2` graph. A **fresh launch** of the scene makes `g1_ros2.start()` fail with
  "An unrelated prim already occupies …/g1_rgb". `sim_record.py` removes them in memory only.
- `main.setup_robot()` rewrites `Scripts/Joints/g1_dofs.json` on every robot start (the
  unexplained `g1_dofs.json` change). `sim_record.py` disables that write.
- `docker/launch_with_usd_path_fix.py` launches Unitree's `sim_main.py` when imported. My first
  attempt imported it and ran `sim_main.py` (with `--enable_dex1_dds`) headless for about 11
  minutes before I stopped it; it also rewrote the git-ignored `isaacsim_logs/isaacsim.log`.
  `sim_record.py` now runs only the fix function.
- The walking policy needs yaw commands near keyboard strength (1.2–1.57 rad/s) to turn at all.

## Reproduce

```bash
cd ~/g1-isaac-sim
# images: FAST-LIO2 + KISS-ICP, and the start-up-patched FAST-LIO2
docker build -t isaac-test/fastlio:humble experiments/odom/fastlio
docker build -t isaac-test/fastlio:patched experiments/odom/fastlio_patched

# 1. record: headless sim on ROS domain 42 (no DDS input; GUI sim can stay open)
experiments/odom/tools/run_sim.sh arcs arcs1          # routes: stand line square turns arcs spin

# 2. 10 Hz scans with per-point time (+ truth as TUM); --noise adds sensor noise
docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp -v $PWD:/w isaac-test/fastlio:humble \
  bash -lc 'cd /w/experiments/odom && python3 tools/prepare_bag.py bags/arcs1 bags/arcs1_noisy --noise'

# 3. odometry
IMAGE=isaac-test/fastlio:patched FASTLIO_ZERO_BG=1 \
  experiments/odom/tools/run_fastlio.sh bags/arcs1_noisy results/eval/arcs1_noisy_zerobg 1.0
docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp -v $PWD:/w isaac-test/fastlio:humble \
  bash -lc 'cd /w/experiments/odom && python3 tools/run_kiss.py bags/arcs1_noisy results/eval/arcs1_noisy_kiss.tum'

# 4. score against the true pose (optional --plot out.png)
docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp -e MPLCONFIGDIR=/tmp -v $PWD:/w isaac-test/fastlio:humble \
  bash -lc 'cd /w/experiments/odom && python3 tools/evaluate.py bags/arcs1_noisy_gt.tum results/eval/arcs1_noisy_zerobg.tum'
```

| File | What |
|---|---|
| `sim_record.py` | headless run: robot start (no DDS, no `g1_dofs.json` write), sensors on domain 42, computed IMU, scripted route, true-pose log |
| `tools/run_sim.sh` | one run + bag recorder |
| `tools/prepare_bag.py` | slices → 10 Hz scans with per-point time; truth as TUM; optional noise |
| `tools/run_fastlio.sh`, `tools/odom_to_tum.py` | FAST-LIO2 replay in an isolated container |
| `tools/run_kiss.py` | KISS-ICP on the same scans |
| `tools/evaluate.py` | error vs. the true pose |
| `config/fastlio_sim.yaml` | FAST-LIO2 settings for the sim lidar + IMU |
| `fastlio/`, `fastlio_patched/` | Docker images |
