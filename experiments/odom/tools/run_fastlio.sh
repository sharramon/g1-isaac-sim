#!/usr/bin/env bash
# Replay a prepared bag through FAST-LIO2 in an isolated container; writes <out>.tum.
#   [IMAGE=isaac-test/fastlio:patched FASTLIO_INIT_COUNT=400 FASTLIO_ZERO_BG=1] run_fastlio.sh <prepared_bag_dir> <out_prefix> [rate]
set -euo pipefail
BAG=$1; OUT=$2; RATE=${3:-0.5}
REPO=$(cd "$(dirname "$0")/../../.." && pwd)
DUR_NS=$(grep -m1 -A1 "^  duration:" "$REPO/experiments/odom/$BAG/metadata.yaml" | grep -o "[0-9]\+" | tail -1)
PLAY_S=$(( DUR_NS / 1000000000 * 2 + 30 ))
ENVS=(); [ -n "${FASTLIO_INIT_COUNT:-}" ] && ENVS+=(-e "FASTLIO_INIT_COUNT=$FASTLIO_INIT_COUNT"); [ -n "${FASTLIO_ZERO_BG:-}" ] && ENVS+=(-e FASTLIO_ZERO_BG=1)
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID=77 "${ENVS[@]}" \
  -v "$REPO:/workspace/Isaac_test" "${IMAGE:-isaac-test/fastlio:humble}" bash -lc "
  source /opt/ros/humble/setup.bash; source /ws/install/setup.bash
  cd /workspace/Isaac_test/experiments/odom
  ros2 run fast_lio fastlio_mapping --ros-args --params-file config/fastlio_sim.yaml -p use_sim_time:=true > $OUT.fastlio.log 2>&1 &
  FL=\$!
  python3 tools/odom_to_tum.py /Odometry $OUT.tum --ros-args -p use_sim_time:=true &
  TU=\$!
  sleep 3
  timeout $PLAY_S ros2 bag play $BAG --clock -r $RATE > $OUT.play.log 2>&1 || true
  sleep 3; kill -9 \$FL \$TU 2>/dev/null || true
  echo poses \$(wc -l < $OUT.tum)"
