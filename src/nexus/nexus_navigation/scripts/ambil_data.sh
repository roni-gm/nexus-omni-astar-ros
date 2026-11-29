#!/bin/bash
# Ambil data A* N kali dengan goal TETAP (robot diam, jalankan T3 dengan follow:=false)
#   rosrun nexus_navigation ambil_data.sh SKENARIO GOAL_X GOAL_Y [N=5]
# contoh:
#   rosrun nexus_navigation ambil_data.sh skenario1 3.20 14.50
SKENARIO=${1:?isi nama skenario}; GX=${2:?isi goal x}; GY=${3:?isi goal y}; N=${4:-5}

if rosnode list 2>/dev/null | grep -q astar_path_follower; then
  echo "PERINGATAN: follower aktif -> robot akan bergerak. Jalankan T3 dengan follow:=false"
  exit 1
fi

rosparam set /astar_plan_server/scenario "$SKENARIO"
echo "Skenario: $SKENARIO | goal: ($GX, $GY) | pengulangan: $N"
for i in $(seq 1 "$N"); do
  echo "--- run $i/$N"
  rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
    "{header: {frame_id: 'map'}, pose: {position: {x: $GX, y: $GY}, orientation: {w: 1.0}}}" > /dev/null
  sleep 3
  tail -n 1 ~/astar_data/astar_log.csv | awk -F, '{printf "    sukses=%s  waktu=%s ms  node=%s  panjang=%s m  waypoint=%s  belok=%s  jarak_min=%s m  tabrakan=%s\n",$6,$12,$14,$15,$16,$17,$18,$19}'
done
echo "Selesai. Ringkasan semua skenario:"
rosrun nexus_plan_server astar_summary.py
