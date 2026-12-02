#!/usr/bin/env bash
# One headless sim run with a bag recorder on ROS domain 42.  run_sim.sh <route> <run_name>
set -uo pipefail
ROUTE=$1; RUN=$2
REPO=$(cd "$(dirname "$0")/../../.." && pwd); cd "$REPO"
docker run --rm -v "$REPO/experiments/odom/results:/r" isaac-test/fastlio:humble rm -rf "/r/$RUN" >/dev/null 2>&1
docker rm -f odom-rec >/dev/null 2>&1; rm -rf "experiments/odom/bags/$RUN"
docker run -d --name odom-rec --network host --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID=42 \
  -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTRTPS_DEFAULT_PROFILES_FILE=/workspace/Isaac_test/config/fastdds_udp.xml \
  -v "$REPO:/workspace/Isaac_test" isaac-test/fastlio:humble bash -lc \
  "source /opt/ros/humble/setup.bash; cd /workspace/Isaac_test/experiments/odom/bags && exec ros2 bag record -o $RUN /g1/lidar/points /g1/imu /tf /clock" >/dev/null
LOG="experiments/odom/${RUN}_console.log"
DISPLAY=${DISPLAY:-:0} timeout 1500 docker compose -f compose_start_unitree.yaml run --rm isaacsim conda run --no-capture-output \
  -n unitree_sim_env python /workspace/Isaac_test/experiments/odom/sim_record.py --headless --enable_cameras \
  --scene /workspace/Isaac_test/Scenes/full_warehouse.usd --route "$ROUTE" --run "$RUN" > "$LOG" 2>&1
echo "EXIT $?" >> "$LOG"
sleep 2; docker stop -t 10 odom-rec >/dev/null 2>&1; docker rm -f odom-rec >/dev/null 2>&1
grep -E "^ODOM" "$LOG" | cut -c1-300
