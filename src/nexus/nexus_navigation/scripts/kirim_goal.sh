#!/bin/bash
# Kirim GOAL resmi pengambilan data (sama untuk semua skenario & uji)
#   rosrun nexus_navigation kirim_goal.sh
GX=-14.38
GY=7.55
echo "Mengirim goal: x=$GX y=$GY (frame map)"
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
"{header: {frame_id: 'map'}, pose: {position: {x: $GX, y: $GY}, orientation: {w: 1.0}}}" > /dev/null
echo "Goal terkirim."
