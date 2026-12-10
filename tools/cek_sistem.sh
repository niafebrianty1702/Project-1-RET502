#!/usr/bin/env bash
# Cek cepat: node apa yang hidup dan topik mana yang benar-benar mengalir. Jalankan di terminal BARU saat simulasi jalan.
# Pakai:  bash ~/ws_v6/src/robot_sim_v6/tools/cek_sistem.sh
source /opt/ros/jazzy/setup.bash
[ -f "${WS:-$HOME/ws_v6}/install/setup.bash" ] && source "${WS:-$HOME/ws_v6}/install/setup.bash"
echo "=== NODE (tiap nama harus muncul SATU kali; ada /detector, /planner, /encoder) ==="
ros2 node list 2>/dev/null | grep -v "^\[WARN" | sort | uniq -c
echo
echo "=== FREKUENSI TOPIK (5 detik per topik; kosong = tidak ada data) ==="
for t in /camera/image_raw /detect/image_annotated /imu /joint_states /encoder/ticks /odom /scan; do
  r=$(timeout 6 ros2 topic hz -w 10 "$t" 2>&1 | grep "average rate" | tail -1)
  printf "%-26s %s\n" "$t" "${r:-TIDAK ADA DATA}"
done
echo
echo "=== OBJEK TERKONFIRMASI (jumlah) ==="
timeout 5 ros2 topic echo /detect/objects --once 2>/dev/null | grep -o '"label"' | wc -l
