#!/bin/bash
# Sinkron jam Jetson ke jam laptop dengan presisi milidetik
J=${J:-nexus@10.184.140.10}
S="-o ControlMaster=auto -o ControlPath=/tmp/ssh_jam_%r@%h -o ControlPersist=60"
ssh $S $J true || { echo "Jetson tidak terjangkau"; exit 1; }   # buka koneksi sekali

ukur() {   # selisih (Jetson - laptop) dalam detik, jeda jaringan dikompensasi
  local t1 r t2
  t1=$(date +%s.%N); r=$(ssh $S $J date +%s.%N); t2=$(date +%s.%N)
  python3 -c "print('%.3f' % ($r - ($t1 + $t2) / 2))"
}

OFF=$(ukur); echo "selisih awal : $OFF detik"
# koreksi dihitung DI JETSON -> jeda SSH tidak berpengaruh
ssh $S $J "sudo date -s @\$(python3 -c 'import time; print(\"%.3f\" % (time.time() - ($OFF)))') > /dev/null"
for i in 1 2 3; do echo "selisih akhir: $(ukur) detik"; done
ssh $S -O exit $J 2>/dev/null
