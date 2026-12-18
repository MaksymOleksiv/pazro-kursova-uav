#!/usr/bin/env bash
# Знімок 3D-сцени Gazebo у screenshots/<назва>.png; камера ставиться над коридором старту.
# Використання: scripts/screenshot.sh <назва> [--no-camera]
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

NAME="${1:?назва знімка}"
mkdir -p "$LAB_DIR/screenshots"

if [ "${2:-}" != "--no-camera" ]; then
    # вигляд згори з нахилом: x=2.5, y=-1.2, z=10; pitch=1.3 рад, yaw=90°
    in_container "gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera \
        --reptype gz.msgs.Boolean --timeout 8000 --req 'pose: {position: {x: 2.5, y: -1.2, z: 10.0}, \
        orientation: {x: -0.427931, y: 0.427931, z: 0.562926, w: 0.562926}}'" >/dev/null
    sleep 5
fi

in_container "rm -rf /tmp/shot && mkdir -p /tmp/shot && gz service -s /gui/screenshot \
    --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 8000 --req 'data: \"/tmp/shot\"' >/dev/null \
    && sleep 2 && cp /tmp/shot/*.png /workspace/screenshots/$NAME.png"
echo "Знімок: screenshots/$NAME.png"
