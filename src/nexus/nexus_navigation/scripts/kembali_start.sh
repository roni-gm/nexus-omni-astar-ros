#!/bin/bash
# Kembalikan robot ke titik START (data perjalanan pulang dicatat sebagai skenario "kembali")
SX=-20.68
SY=1.60
SEKARANG=$(rosparam get /astar_plan_server/scenario 2>/dev/null)
if [ -n "$SEKARANG" ] && [ "$SEKARANG" != "kembali" ]; then echo "$SEKARANG" > /tmp/skenario_sebelum; fi
rosparam set /astar_plan_server/scenario kembali
echo "Kembali ke START: x=$SX y=$SY"
rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
"{header: {frame_id: 'map'}, pose: {position: {x: $SX, y: $SY}, orientation: {w: 1.0}}}" > /dev/null
echo "Goal START terkirim."
