#!/usr/bin/env bash
# Запуск місії (planner_node + mission_node) у вже запущеній симуляції (scripts/start.sh).
# Аргументи передаються в launch, наприклад:
#   scripts/mission.sh scenario:=T5 tolerance:=0.1 run_name:=T5_tol010
# Результати: results/runs/<run_name>/ (telemetry.csv, events.csv, summary.json)
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    echo "Симуляція не запущена. Спершу: bash scripts/start.sh" >&2
    exit 1
fi
bash "$LAB_DIR/scripts/build_ws.sh" >/dev/null
mkdir -p "$LAB_DIR/logs"
LOG_FILE="$LAB_DIR/logs/mission_$(date +%Y%m%d_%H%M%S).log"
docker exec -t "$CONTAINER" bash -c \
    "source ~/.bashrc_lab && ros2 launch uav_mission mission.launch.py $*" | tee "$LOG_FILE"
echo "Журнал: $LOG_FILE"
