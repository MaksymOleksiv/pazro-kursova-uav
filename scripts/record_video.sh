#!/usr/bin/env bash
# Відео польоту з камерою згори для сценарію T2, T3 або T4 (типово T4).
#   SCENARIO=T2 scripts/record_video.sh [файл.mp4]  політ + запис (типово results/flight_<сценарій>.mp4)
#   ENCODE_ONLY=1 scripts/record_video.sh           лише перекодувати вже зняті кадри
# VIDEO_CROP — область 3D-сцени на екрані 1600×900: "ширина:висота:x:y".
# Потрібен ffmpeg на комп'ютері (macOS: brew install ffmpeg).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

SCENARIO="${SCENARIO:-T4}"
OUT="${1:-$LAB_DIR/results/flight_$SCENARIO.mp4}"
RUN_NAME="${RUN_NAME:-video_$SCENARIO}"
CROP="${VIDEO_CROP:-1280:720:0:80}"
FRAMES_REL="logs/video_frames"
FRAMES="$LAB_DIR/$FRAMES_REL"
command -v ffmpeg >/dev/null || { echo "Потрібен ffmpeg (brew install ffmpeg)" >&2; exit 1; }

if [ "${ENCODE_ONLY:-0}" != 1 ]; then
    rm -rf "$FRAMES" "$LAB_DIR/results/runs/$RUN_NAME"
    bash "$LAB_DIR/scripts/start.sh" rviz:=false gui:=false
    echo "Відкриваю вікно Gazebo для запису..."
    docker exec -d "$CONTAINER" bash -c "source ~/.bashrc_lab && gz sim -g --force-version 8 \
        --gui-config /workspace/ros_ws/src/uav_mission/config/video_gui.config > /tmp/gz_video_gui.log 2>&1"
    sleep "${GUI_WAIT:-40}"   # програмний рендеринг під Rosetta: вікно з'являється за 20–40 с

    # запис починається з arm — без хвилини очікування на землі
    docker exec -d "$CONTAINER" python3 /workspace/scripts/grab_frames.py "/workspace/$FRAMES_REL" \
        --start-file "/workspace/results/runs/$RUN_NAME/events.csv" --start-text ",ARM,state"
    SKIP_START=1 bash "$LAB_DIR/scripts/scenario.sh" "$SCENARIO" "run_name:=$RUN_NAME"
    sleep 2
    touch "$FRAMES/STOP"
    for _ in $(seq 1 30); do [ -f "$FRAMES/frames.ffconcat" ] && break; sleep 1; done
    bash "$LAB_DIR/scripts/stop.sh" >/dev/null 2>&1 || true
    # запуск для відео не входить до таблиць експериментів
    mkdir -p "$LAB_DIR/results/video_runs"
    rm -rf "$LAB_DIR/results/video_runs/$RUN_NAME"
    mv "$LAB_DIR/results/runs/$RUN_NAME" "$LAB_DIR/results/video_runs/$RUN_NAME"
fi

ffmpeg -y -loglevel error -f concat -safe 0 -i "$FRAMES/frames.ffconcat" \
    -vf "crop=$CROP,fps=25,scale=trunc(iw/2)*2:trunc(ih/2)*2,format=yuv420p" \
    -c:v libx264 -preset medium -crf 22 -movflags +faststart "$OUT"
echo "Відео: $OUT"
