#!/usr/bin/env bash
cd "$(dirname "$0")" || exit 1
COMPOSE="compose_start_unitree.yaml"
# Path to your unitree_sim_isaaclab checkout (robot assets and sim_main.py are mounted from it).
export UNITREE_SIM_DIR="${UNITREE_SIM_DIR:-$HOME/unitree_sim_isaaclab}"

case "${1:-run}" in
    start)   docker compose -f "$COMPOSE" up -d ;;
    stop)    docker compose -f "$COMPOSE" stop ;;
    restart) docker compose -f "$COMPOSE" restart ;;
    run)     docker compose -f "$COMPOSE" up ;;
    logs)    docker compose -f "$COMPOSE" logs -f ;;
    kill)    docker compose -f "$COMPOSE" kill ;;
    *)
        echo "Usage: $0 {start|stop|restart|run|logs|kill}"
        exit 1
        ;;
esac
