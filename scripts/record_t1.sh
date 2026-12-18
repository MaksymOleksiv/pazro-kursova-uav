#!/usr/bin/env bash
# Відео T1: вікно Gazebo з дроном і термінал контейнера, де виконуються перевірки системи.
#   scripts/record_t1.sh [файл.mp4]      (типово results/flight_T1.mp4)
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

OUT="${1:-$LAB_DIR/results/flight_T1.mp4}"
FRAMES_REL="logs/video_frames_T1"
FRAMES="$LAB_DIR/$FRAMES_REL"
command -v ffmpeg >/dev/null || { echo "Потрібен ffmpeg (brew install ffmpeg)" >&2; exit 1; }

rm -rf "$FRAMES"
bash "$LAB_DIR/scripts/start.sh" rviz:=false gui:=false
echo "Відкриваю вікно Gazebo..."
docker exec -d "$CONTAINER" bash -c "source ~/.bashrc_lab && gz sim -g --force-version 8 \
    --gui-config /workspace/ros_ws/src/uav_mission/config/video_gui.config > /tmp/gz_video_gui.log 2>&1"
sleep "${GUI_WAIT:-40}"

docker exec -d "$CONTAINER" python3 /workspace/scripts/grab_frames.py "/workspace/$FRAMES_REL"
sleep 2
# термінал праворуч поверх вікна Gazebo; після перевірок ще кілька секунд показує результат
docker exec -d "$CONTAINER" bash -c "xterm -display :1 -geometry 84x48+905+0 -fa 'DejaVu Sans Mono' -fs 12 \
    -bg '#15233B' -fg '#F5F4EF' -T 'T1: перевірка системи' -e bash -c \
    'echo \"\$ bash scripts/check_system.sh\"; echo; bash /workspace/scripts/t1_checks.sh | tee /tmp/t1_video.txt; sleep 8'"
sleep 3
while docker exec "$CONTAINER" pgrep -x xterm >/dev/null; do sleep 1; done
touch "$FRAMES/STOP"
for _ in $(seq 1 30); do [ -f "$FRAMES/frames.ffconcat" ] && break; sleep 1; done
docker exec "$CONTAINER" cat /tmp/t1_video.txt | tail -3
bash "$LAB_DIR/scripts/stop.sh" >/dev/null 2>&1 || true

ffmpeg -y -loglevel error -f concat -safe 0 -i "$FRAMES/frames.ffconcat" \
    -vf "fps=25,format=yuv420p" -c:v libx264 -preset medium -crf 22 -movflags +faststart "$OUT"
echo "Відео: $OUT"
