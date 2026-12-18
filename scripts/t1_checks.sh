#!/usr/bin/env bash
# T1: перевірки всередині контейнера (викликається з scripts/check_system.sh;
# у відео T1 запускається просто в терміналі контейнера).
source ~/.bashrc_lab
ok=0; fail=0
check() {  # опис, команда
    if eval "$2" >/dev/null 2>&1; then echo "[OK]   $1"; ok=$((ok+1)); else echo "[FAIL] $1"; fail=$((fail+1)); fi
}
echo "T1. Перевірка системи, $(date "+%Y-%m-%d %H:%M:%S")"
echo
echo "Вузли:"; ros2 node list | sed "s/^/  /"
echo
for node in /ap_v1 /slam_toolbox /ros_gz_bridge /robot_state_publisher; do
    check "вузол $node" "ros2 node list | grep -qx $node"
done
for topic in /ap/v1/status /odometry /scan /map /tf /clock; do
    check "тема $topic надходить" "timeout 10 ros2 topic echo --once $topic"
done
for srv in /ap/v1/prearm_check /ap/v1/mode_switch /ap/v1/arm_motors /ap/v1/experimental/takeoff; do
    check "сервіс $srv" "ros2 service list | grep -qx $srv"
done
check "TF map → base_link" "timeout 10 ros2 run tf2_ros tf2_echo map base_link 2>&1 | grep -q Translation"
check "TF base_link → base_scan" "timeout 10 ros2 run tf2_ros tf2_echo base_link base_scan 2>&1 | grep -q Translation"
check "pre-arm check пройдено" "ros2 service call /ap/v1/prearm_check std_srvs/srv/Trigger | grep -q success=True"
echo
echo "Частота /scan:"; timeout 6 ros2 topic hz /scan 2>/dev/null | grep "average rate" | tail -1 | sed "s/^/  /"
echo "Частота /odometry:"; timeout 6 ros2 topic hz /odometry 2>/dev/null | grep "average rate" | tail -1 | sed "s/^/  /"
echo
echo "Результат: $ok перевірок пройдено, $fail не пройдено"
[ "$fail" -eq 0 ] && echo "Система готова до виконання місії" || echo "Система НЕ готова"
[ "$fail" -eq 0 ]
