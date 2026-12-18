#!/usr/bin/env bash
# Модульні тести ядра (планувальник, карта, згладжування, маршрут, безпека) з покриттям.
# Симуляція не потрібна: тести запускаються в тимчасовому контейнері.
# Використання: scripts/test.sh [аргументи pytest]
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

IMAGE="$(compose config --images | head -n 1)"
docker run --rm -v "$LAB_DIR:/workspace" -w /workspace/ros_ws/src/uav_mission "$IMAGE" \
    python3 -m pytest -p no:cacheprovider --cov=uav_mission --cov-report=term-missing test "$@"
