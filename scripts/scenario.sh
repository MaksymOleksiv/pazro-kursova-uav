#!/usr/bin/env bash
# Сценарії випробувань (таблиця 5 методички) з чистого запуску симуляції.
#   scripts/scenario.sh T2 [аргументи місії]   маршрут без додаткової перешкоди
#   scripts/scenario.sh T3 [аргументи місії]   перешкода створена до зльоту
#   scripts/scenario.sh T4 [аргументи місії]   перешкода з'являється під час польоту
#   scripts/scenario.sh T5 tolerance:=0.1    T5: маршрут T2 зі зміненим досліджуваним параметром
# Положення перешкод можна змінити: T3_OBSTACLE="-3.0 0.55" T4_OBSTACLE="-3.0 0.57"
# T4_TRIGGER — точка, на шляху до якої з'являється перешкода (типово P1: найдовший
# відрізок; перешкода не ближче 0,6 м до P5 і з'являється приблизно за 1,5–2 м перед дроном).
# SKIP_START=1 — не перезапускати симуляцію (її вже запущено, як у record_video.sh).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

SCENARIO="${1:?T2, T3, T4 або T5}"
shift
T3_OBSTACLE="${T3_OBSTACLE:--3.0 0.55}"
T4_OBSTACLE="${T4_OBSTACLE:--3.0 0.57}"
T4_TRIGGER="${T4_TRIGGER:-P1}"

RUN_NAME="${SCENARIO}_$(date +%Y%m%d_%H%M%S)"
for arg in "$@"; do
    case "$arg" in run_name:=*) RUN_NAME="${arg#run_name:=}" ;; esac
done
ARGS=("scenario:=$SCENARIO" "run_name:=$RUN_NAME" "$@")
EVENTS="$LAB_DIR/results/runs/$RUN_NAME/events.csv"
OBSTACLES="$LAB_DIR/results/runs/$RUN_NAME/obstacles.txt"

add_obstacle() {  # x y — додати перешкоду 0.6 × 0.6 м і записати її для графіка
    bash "$LAB_DIR/scripts/obstacle.sh" add "$1" "$2"
    mkdir -p "$(dirname "$OBSTACLES")"
    echo "$1 $2 0.6 0.6" >> "$OBSTACLES"
}

spawn_report() {  # x y — де був дрон, коли з'явилася перешкода (за телеметрією)
    local telemetry="$LAB_DIR/results/runs/$RUN_NAME/telemetry.csv"
    tail -n 1 "$telemetry" | awk -F, -v ox="$1" -v oy="$2" '{
        dx = $3 - ox; dy = $4 - oy; if (dx < 0) dx = -dx; if (dy < 0) dy = -dy;
        dx = (dx > 0.3) ? dx - 0.3 : 0; dy = (dy > 0.3) ? dy - 0.3 : 0;
        printf "Дрон у (%.2f, %.2f), до краю перешкоди %.2f м\n", $3, $4, sqrt(dx*dx + dy*dy) }' \
        | tee "$LAB_DIR/results/runs/$RUN_NAME/obstacle_spawn.txt"
}

[ "${SKIP_START:-0}" = 1 ] || bash "$LAB_DIR/scripts/start.sh" rviz:=false

case "$SCENARIO" in
T2|T5) bash "$LAB_DIR/scripts/mission.sh" "${ARGS[@]}" ;;
T3)
    # shellcheck disable=SC2086
    add_obstacle $T3_OBSTACLE
    sleep 3  # SLAM має побачити перешкоду до зльоту
    bash "$LAB_DIR/scripts/mission.sh" "${ARGS[@]}"
    ;;
T4)
    bash "$LAB_DIR/scripts/mission.sh" "${ARGS[@]}" &
    MISSION_PID=$!
    echo "Очікування, поки дрон полетить до $T4_TRIGGER..."
    until grep -q "goal,\"$T4_TRIGGER (" "$EVENTS" 2>/dev/null; do
        if ! kill -0 "$MISSION_PID" 2>/dev/null; then
            echo "Місія завершилась раніше, ніж з'явилася перешкода" >&2
            exit 1
        fi
        sleep 0.2
    done
    # shellcheck disable=SC2086
    add_obstacle $T4_OBSTACLE
    # shellcheck disable=SC2086
    spawn_report $T4_OBSTACLE
    wait "$MISSION_PID"
    ;;
*) echo "Невідомий сценарій $SCENARIO" >&2; exit 1 ;;
esac

echo "Результати: results/runs/$RUN_NAME"
docker exec "$CONTAINER" python3 /workspace/analysis/plot_run.py "/workspace/results/runs/$RUN_NAME" 2>/dev/null || true
