#!/usr/bin/env bash
# Додати або прибрати перешкоду (коробку 3 м заввишки) у запущеній симуляції.
# Використання:
#   scripts/obstacle.sh add <x> <y> [розмір_x] [розмір_y] [назва]   (типово 0.6 × 0.6 м, obstacle)
#   scripts/obstacle.sh remove [назва]
# Координати — у системі світу Gazebo (= system map, бо дрон стартує в (0, 0)).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

WORLD=maze
ACTION="${1:?add або remove}"

case "$ACTION" in
add)
    X="${2:?x}"; Y="${3:?y}"; SX="${4:-0.6}"; SY="${5:-0.6}"; NAME="${6:-obstacle}"
    mkdir -p "$LAB_DIR/logs"
    cat > "$LAB_DIR/logs/$NAME.sdf" <<SDF
<?xml version="1.0"?>
<sdf version="1.9">
  <model name="$NAME">
    <static>true</static>
    <link name="link">
      <pose>0 0 1.5 0 0 0</pose>
      <collision name="collision"><geometry><box><size>$SX $SY 3</size></box></geometry></collision>
      <visual name="visual">
        <geometry><box><size>$SX $SY 3</size></box></geometry>
        <material><diffuse>0.8 0.2 0.1 1</diffuse><ambient>0.8 0.2 0.1 1</ambient></material>
      </visual>
    </link>
  </model>
</sdf>
SDF
    in_container "gz service -s /world/$WORLD/create --reqtype gz.msgs.EntityFactory \
        --reptype gz.msgs.Boolean --timeout 5000 \
        --req 'sdf_filename: \"/workspace/logs/$NAME.sdf\", name: \"$NAME\", \
               pose: {position: {x: $X, y: $Y, z: 0}}'" | grep -q "data: true" \
        && echo "Перешкоду $NAME ($SX × $SY м) додано в ($X, $Y)" \
        || { echo "Не вдалося додати перешкоду" >&2; exit 1; }
    ;;
remove)
    NAME="${2:-obstacle}"
    in_container "gz service -s /world/$WORLD/remove --reqtype gz.msgs.Entity \
        --reptype gz.msgs.Boolean --timeout 5000 --req 'name: \"$NAME\", type: MODEL'" \
        | grep -q "data: true" && echo "Перешкоду $NAME прибрано" \
        || { echo "Не вдалося прибрати $NAME" >&2; exit 1; }
    ;;
*)
    echo "Невідома дія $ACTION (add або remove)" >&2; exit 1 ;;
esac
