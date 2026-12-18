#!/usr/bin/env bash
# Складання робочого простору ros_ws (пакет uav_mission).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
    compose up -d
fi
in_container "cd /workspace/ros_ws && colcon build --symlink-install --packages-select uav_mission"
