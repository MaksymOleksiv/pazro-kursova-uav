#!/usr/bin/env bash
# T1: перевірка готовності системи — вузли, теми, сервіси ArduPilot і TF (FR-1).
# Симуляція має бути запущена (scripts/start.sh). Звіт: results/T1_system_check.txt
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

REPORT="$LAB_DIR/results/T1_system_check.txt"
mkdir -p "$LAB_DIR/results"

docker exec "$CONTAINER" bash /workspace/scripts/t1_checks.sh | tee "$REPORT"
