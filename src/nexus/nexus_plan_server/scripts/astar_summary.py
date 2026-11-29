#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Rata-rata & simpangan baku dari ~/astar_data/astar_log.csv
Pakai: rosrun nexus_plan_server astar_summary.py [n_terakhir=5]"""
from __future__ import print_function
import csv, math, os, sys
from collections import OrderedDict

n_last = int(sys.argv[1]) if len(sys.argv) > 1 else 5
path = os.path.expanduser('~/astar_data/astar_log.csv')
rows = [r for r in csv.DictReader(open(path))
        if r['sukses'] == 'true' and r['replan'] == 'false']

groups = OrderedDict()
for r in rows:
    key = (r['skenario'], r['heuristic_weight'], r['smooth_path'])
    groups.setdefault(key, []).append(r)

metrics = ['waktu_pencarian_ms', 'node_dieksplorasi', 'panjang_jalur_m',
           'jumlah_waypoint', 'jumlah_titik_belok', 'jarak_min_rintangan_m']

out_path = os.path.expanduser('~/astar_data/astar_ringkasan.csv')
with open(out_path, 'w') as f:
    wr = csv.writer(f)
    wr.writerow(['skenario', 'heuristic_weight', 'smooth_path', 'n', 'metrik',
                 'rata_rata', 'simpangan_baku'])
    for key, rs in groups.items():
        rs = rs[-n_last:]
        n = len(rs)
        print('\n=== %s | w=%s | smooth=%s | n=%d ===' % (key[0], key[1], key[2], n))
        r0 = rs[0]
        print('  start=(%s, %s)  goal=(%s, %s)  garis lurus=%s m'
              % (r0['start_x'], r0['start_y'], r0['goal_x'], r0['goal_y'],
                 r0['jarak_garis_lurus_m']))
        for m in metrics:
            v = [float(r[m]) for r in rs]
            mean = sum(v) / n
            sd = math.sqrt(sum((x - mean) ** 2 for x in v) / (n - 1)) if n > 1 else 0.0
            print('  %-24s %10.3f +/- %.3f' % (m, mean, sd))
            wr.writerow([key[0], key[1], key[2], n, m, '%.3f' % mean, '%.3f' % sd])
        col = sum(1 for r in rs if r['tabrakan'] == 'Ya')
        print('  %-24s %d dari %d' % ('tabrakan', col, n))
        wr.writerow([key[0], key[1], key[2], n, 'tabrakan', '%d dari %d' % (col, n), ''])
print('\nRingkasan disimpan: %s' % out_path)
