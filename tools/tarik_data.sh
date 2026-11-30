#!/bin/bash
# Salin data robot ke laptop TERUS-MENERUS (jalankan di laptop, biarkan terminal terbuka).
# Data masuk ke ~/nexus_rviz/data_TA. Setiap run selesai, hasilnya langsung tampil di sini.
ROBOT=${ROBOT:-nexus@10.184.140.10}
DEST=${DEST:-$HOME/nexus_rviz/data_TA}
mkdir -p "$DEST"
command -v rsync >/dev/null || { echo "Pasang dulu: sudo apt install rsync"; exit 1; }
echo "Menyalin $ROBOT:~/astar_data -> $DEST setiap 3 detik (Ctrl+C untuk berhenti)"
LAST=""
OFFLINE=0
while true; do
  if rsync -a --timeout=5 "$ROBOT:astar_data/" "$DEST/" 2>/dev/null; then
    [ "$OFFLINE" = 1 ] && echo "$(date +%T) robot terhubung lagi" && OFFLINE=0
    F="$DEST/astar_run_log.csv"
    if [ -f "$F" ]; then
      N=$(wc -l < "$F")
      if [ -n "$LAST" ] && [ "$N" -gt "$LAST" ]; then
        python3 - "$F" "$LAST" << 'PY'
import csv, sys
rows = list(csv.DictReader(open(sys.argv[1])))
for r in rows[int(sys.argv[2]) - 1:]:
    print('\n=== %s | UJI KE-%s | %s %s | %s ===' % (r['skenario'], r.get('uji_ke') or '-', r.get('tanggal', ''), r.get('jam', ''), r['status']))
    for k, lbl in [('waktu_pencarian_ms', 'Waktu pencarian (ms)'), ('node_dieksplorasi', 'Node dieksplorasi'),
                   ('panjang_jalur_m', 'Panjang jalur (m)'), ('jumlah_waypoint', 'Jumlah waypoint'),
                   ('jumlah_titik_belok', 'Jumlah titik belok'), ('waktu_tempuh_s', 'Waktu start->goal (s)'),
                   ('deteksi_rintangan', 'Deteksi obstacle (kali)'), ('celah_min_rintangan_m', 'Celah min obstacle (m)')]:
        if r.get(k):
            print('  %-25s %s' % (lbl, r[k]))
PY
      fi
      LAST=$N
    fi
  else
    [ "$OFFLINE" = 0 ] && echo "$(date +%T) robot tidak terjangkau, mencoba lagi... (data aman di robot)"
    OFFLINE=1
  fi
  sleep 3
done
