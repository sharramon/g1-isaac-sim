#!/usr/bin/env bash
# Start or stop the Quest map stack: PC hub, sim robot agent, mapping (nvblox + mesh_packer + RViz).
# Isaac Sim + start_all.py is a separate step (docs/MAPPING_SETUP.md).
#   ./quest_map.sh up | down | restart | ps
set -euo pipefail
cd "$(dirname "$0")"

FILES=(compose_neck_hub.yaml compose_sim_neck_agent.yaml compose_mapping.yaml)

case "${1:-}" in
  up)      for f in "${FILES[@]}"; do docker compose -f "$f" up -d; done ;;
  down)    for ((i=${#FILES[@]}-1; i>=0; i--)); do docker compose -f "${FILES[i]}" down; done ;;
  restart) for f in "${FILES[@]}"; do docker compose -f "$f" restart; done ;;
  ps)      docker ps --filter name=isaac-test --format 'table {{.Names}}\t{{.Status}}' ;;
  *)       echo "usage: $0 up|down|restart|ps" >&2; exit 1 ;;
esac
