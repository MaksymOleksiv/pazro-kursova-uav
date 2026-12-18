#!/usr/bin/env bash
# Налаштування редактора коду (VS Code / Zed), щоб він не підкреслював імпорти
# rclpy, nav_msgs, geometry_msgs, std_srvs, ardupilot_msgs.
# ROS 2 Humble не встановлюється на macOS напряму, тому Python-бібліотеки
# копіюються з уже зібраного Docker-образу в .ros_python/ (лише для підказок
# редактора, запускати код усе одно треба в контейнері через scripts/run.sh).
# Використання: scripts/setup_editor.sh
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

TARGET="$LAB_DIR/.ros_python"

if ! docker info >/dev/null 2>&1; then
    echo "Docker не запущений — відкрийте Docker Desktop і повторіть" >&2
    exit 1
fi

IMAGE="$(compose config --images | head -n 1)"
if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    echo "Немає образу $IMAGE — спочатку виконайте scripts/build_image.sh" >&2
    exit 1
fi

# Тимчасовий контейнер не запускається, з нього лише копіюються файли
TMP_CONTAINER="$(docker create "$IMAGE")"
trap 'docker rm -f "$TMP_CONTAINER" >/dev/null 2>&1' EXIT

rm -rf "$TARGET"
mkdir -p "$TARGET"

copy() {
    local source="$1" name="$2"
    echo "Копіювання $source"
    docker cp "$TMP_CONTAINER:$source" "$TARGET/$name" >/dev/null
}

copy /opt/ros/humble/lib/python3.10/site-packages ros_site
copy /opt/ros/humble/local/lib/python3.10/dist-packages ros_dist
copy /opt/ardu_ws/install/ardupilot_msgs/local/lib/python3.10/dist-packages ardupilot

# Редактору потрібні лише .py-файли: прибираємо скомпільовані бібліотеки,
# C-код і кеш, щоб каталог займав менше місця
find "$TARGET" \( -name "__pycache__" -o -name "*.egg-info" \) -type d -prune -exec rm -rf {} +
find "$TARGET" -type f \( -name "*.so" -o -name "*.c" -o -name "*.pyc" \) -delete

# pyrightconfig.json читають і Pylance у VS Code, і pyright у Zed;
# typeCheckingMode off — підкреслюються лише нерозв'язані імпорти й синтаксис
cat > "$LAB_DIR/pyrightconfig.json" <<'EOF'
{
  "pythonVersion": "3.10",
  "typeCheckingMode": "off",
  "extraPaths": [
    "ros_ws/src/uav_mission",
    ".ros_python/ros_dist",
    ".ros_python/ros_site",
    ".ros_python/ardupilot"
  ],
  "exclude": [
    ".ros_python",
    ".sitl",
    "ros_ws/build",
    "ros_ws/install",
    "ros_ws/log"
  ],
  "reportMissingModuleSource": "none"
}
EOF

echo "Готово: $(du -sh "$TARGET" | cut -f1) у .ros_python/, створено pyrightconfig.json"
echo "Відкрийте в редакторі саму теку проєкту ($LAB_DIR)"
echo "і перезапустіть його (VS Code: Cmd+Shift+P → Developer: Reload Window)"
