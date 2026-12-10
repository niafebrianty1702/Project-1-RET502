#!/usr/bin/env bash
# Matikan SEMUA proses simulasi (Gazebo, RViz, bridge, node robot_sim_v5/v6) supaya bisa mulai dari nol.
# Pakai:  bash ~/ws_v6/src/robot_sim_v6/tools/stop_all.sh
# Pola memakai "install/robot_sim_v?/lib" (bukan "robot_sim_v6" polos) supaya skrip ini tidak mematikan dirinya sendiri.
for pat in "ros2 launch robot_sim" "ros2 run robot_sim" "install/robot_sim_v[0-9]/lib" "rviz2" "gz sim" "ruby.*gz" \
           "parameter_bridge" "robot_state_publisher" "static_transform_publisher"; do
  pkill -f "$pat" 2>/dev/null
done
sleep 2
for pat in "install/robot_sim_v[0-9]/lib" "rviz2" "gz sim" "parameter_bridge"; do
  pkill -9 -f "$pat" 2>/dev/null
done
command -v ros2 >/dev/null 2>&1 && ros2 daemon stop >/dev/null 2>&1
sleep 1
sisa=$(ps aux | grep -E "gz sim|rviz2|ros_gz|install/robot_sim_v|parameter_bridge|robot_state_publisher" | grep -v grep | grep -v stop_all)
if [ -z "$sisa" ]; then echo "Bersih. Semua proses simulasi sudah mati."; else echo "Masih ada proses tersisa:"; echo "$sisa"; fi
