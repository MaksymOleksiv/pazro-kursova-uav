#!/usr/bin/env bash
# Повна програма випробувань (розділ 9): T1–T4 і T5 — допуск 0,10 / 0,20 / 0,40 м.
# Кожен запуск починається з чистої симуляції (однакові початкові умови).
# Використання: scripts/experiments.sh [кількість повторів T5, типово 3]
# Триває ~3 хв на запуск. Підсумок: results/experiments.csv, results/*.png
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

REPEATS="${1:-3}"
TOLERANCES="${TOLERANCES:-0.10 0.20 0.40}"
LOG="$LAB_DIR/logs/experiments_$(date +%Y%m%d_%H%M%S).log"
mkdir -p "$LAB_DIR/logs"

run() {  # назва, команда...
    local name="$1"; shift
    echo "=== $(date +%H:%M:%S) $name" | tee -a "$LOG"
    if "$@" >> "$LOG" 2>&1; then echo "    готово" | tee -a "$LOG"
    else echo "    ПОМИЛКА (див. $LOG)" | tee -a "$LOG"; fi
}

run "T1 перевірка системи" bash -c "bash '$LAB_DIR/scripts/start.sh' rviz:=false && bash '$LAB_DIR/scripts/check_system.sh'"
run "T2 базовий маршрут" bash "$LAB_DIR/scripts/scenario.sh" T2 run_name:=T2_base
run "T3 статична перешкода" bash "$LAB_DIR/scripts/scenario.sh" T3 run_name:=T3_static
run "T4 динамічна перешкода" bash "$LAB_DIR/scripts/scenario.sh" T4 run_name:=T4_dynamic
for tol in $TOLERANCES; do
    for r in $(seq 1 "$REPEATS"); do
        run "T5 допуск $tol, повтор $r" bash "$LAB_DIR/scripts/scenario.sh" T5 \
            "tolerance:=$tol" "run_name:=T5_tol${tol}_r$r"
    done
done
bash "$LAB_DIR/scripts/stop.sh" >> "$LOG" 2>&1
run "аналіз результатів" docker run --rm -v "$LAB_DIR:/workspace" -w /workspace \
    "$(compose config --images | head -n 1)" python3 analysis/experiments.py
echo "Журнал: $LOG"
