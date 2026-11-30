#!/bin/bash
# Ambil data A* N kali dengan goal TETAP (robot diam, jalankan T3 dengan follow:=false)
#   rosrun nexus_navigation ambil_data.sh SKENARIO GOAL_X GOAL_Y [N=5]
# contoh:
#   rosrun nexus_navigation ambil_data.sh skenario1 9.85 14.20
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
  python3 - ~/astar_data/astar_log.csv << 'PY'
import csv, sys
r = list(csv.DictReader(open(sys.argv[1])))[-1]
g = lambda k: r.get(k, '')
print('    %s %s | goal_ke=%s | sukses=%s | waktu=%s ms | node=%s | panjang=%s m | waypoint=%s | belok=%s | jarak_min=%s m | tabrakan=%s'
      % (g('tanggal'), g('jam'), g('goal_ke'), g('sukses'), g('waktu_pencarian_ms'), g('node_dieksplorasi'),
         g('panjang_jalur_m'), g('jumlah_waypoint'), g('jumlah_titik_belok'), g('jarak_min_rintangan_m'), g('tabrakan')))
PY
done
echo "Selesai. Ringkasan semua skenario:"
rosrun nexus_plan_server astar_summary.py
