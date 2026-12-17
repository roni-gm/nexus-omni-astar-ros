#!/bin/bash
# Kirim GOAL resmi pengambilan data (sama untuk semua skenario & uji)
#   rosrun nexus_navigation kirim_goal.sh
GX=-5.76
GY=5.00
if [ -f /tmp/skenario_sebelum ]; then rosparam set /astar_plan_server/scenario "$(cat /tmp/skenario_sebelum)"; rm -f /tmp/skenario_sebelum; fi
echo "Skenario: $(rosparam get /astar_plan_server/scenario)"
echo "Mengirim goal: x=$GX y=$GY (frame map)"
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
"{header: {frame_id: 'map'}, pose: {position: {x: $GX, y: $GY}, orientation: {w: 1.0}}}" > /dev/null
echo "Goal terkirim."
