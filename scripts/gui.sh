#!/usr/bin/env bash
# Перезапуск лише вікна Gazebo (симуляція не зупиняється). Потрібен, коли картинка
# у вікні застигла, хоча політ за журналом і /odometry триває.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

docker exec "$CONTAINER" bash -c \
    "pgrep -f 'ruby /usr/bin/gz sim.* [-]g( |$)' | xargs -r kill -9; sleep 1"
docker exec -d "$CONTAINER" bash -c \
    "source ~/.bashrc_lab && gz sim -g -v4 --force-version 8 > /tmp/gz_gui.log 2>&1"
echo "Вікно Gazebo перезапускається (20–40 с)."
[ -n "$GUI_HINT" ] && echo "$GUI_HINT"
