#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
run_logger.py - Pencatat data PER RUN: dari goal diberikan sampai goal tercapai.

Membaca:
  /move_base_simple/goal  -> awal run (waktu, posisi start, goal)
  /rosout_agg             -> baris 'A* data: ...' (planner) dan
                             'goal tercapai' / 'rintangan ...' (follower)
  TF map -> base_footprint -> jarak tempuh aktual & error posisi akhir

Menulis (langsung disimpan ke disk setiap run selesai):
  ~/astar_data/astar_run_log.csv        satu baris per run
  ~/astar_data/astar_run_ringkasan.csv  rata-rata & simpangan baku per skenario

follow:=false (robot diam) -> run selesai saat jalur pertama dibuat.
"""
from __future__ import print_function, division

import csv
import datetime
import math
import os
import re

import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from rosgraph_msgs.msg import Log
from tf.transformations import euler_from_quaternion

KOLOM = [
    'run', 'skenario', 'uji_ke', 'tanggal', 'jam', 'sesi', 'goal_ke', 'heuristic_weight', 'smooth_path', 'mode', 'status',
    'start_x', 'start_y', 'goal_x', 'goal_y', 'jarak_garis_lurus_m',
    'waktu_pencarian_ms', 'node_dieksplorasi', 'panjang_jalur_m', 'jumlah_waypoint',
    'jumlah_titik_belok', 'jarak_min_rintangan_m', 'tabrakan',
    'waktu_tempuh_s', 'jarak_tempuh_aktual_m', 'error_posisi_akhir_m',
    'posisi_akhir_x', 'posisi_akhir_y', 'error_x_m', 'error_y_m', 'kecepatan_rata_rata_mps',
    'jumlah_replan', 'deteksi_rintangan', 'celah_min_rintangan_m',
]
ANGKA = ['jarak_garis_lurus_m', 'waktu_pencarian_ms', 'node_dieksplorasi', 'panjang_jalur_m',
         'jumlah_waypoint', 'jumlah_titik_belok', 'jarak_min_rintangan_m', 'waktu_tempuh_s',
         'jarak_tempuh_aktual_m', 'error_posisi_akhir_m', 'error_x_m', 'error_y_m', 'kecepatan_rata_rata_mps',
         'jumlah_replan', 'deteksi_rintangan']
# kunci di baris 'A* data:' -> kolom CSV
PETA = {'sesi': 'sesi', 'goal_ke': 'goal_ke', 'skenario': 'skenario', 'heuristic_weight': 'heuristic_weight',
        'smooth_path': 'smooth_path', 'waktu_pencarian_ms': 'waktu_pencarian_ms',
        'node': 'node_dieksplorasi', 'panjang_m': 'panjang_jalur_m',
        'waypoint': 'jumlah_waypoint', 'titik_belok': 'jumlah_titik_belok',
        'jarak_min_m': 'jarak_min_rintangan_m', 'tabrakan': 'tabrakan'}


def parse_astar(text):
    """'A* data: k: v, k: v, ...' -> dict, atau None jika bukan baris data A*."""
    i = text.find('A* data:')
    if i < 0:
        return None
    d = {}
    for part in text[i + len('A* data:'):].split(','):
        if ':' in part:
            k, v = part.split(':', 1)
            d[k.strip()] = v.strip()
    return d


def parse_rintangan(text):
    """Pesan follower tentang rintangan -> celah (m), nan jika tidak ada angka,
    None jika bukan pesan rintangan."""
    if 'Follower' not in text or 'rintangan' not in text:
        return None
    m = re.search(r'celah\s+([0-9.]+)', text)
    return float(m.group(1)) if m else float('nan')


def ringkas(rows):
    """Rata-rata & simpangan baku sampel per (skenario, w, smooth, mode), hanya run berhasil."""
    grup = {}
    for r in rows:
        if r.get('status') not in ('sampai', 'diam'):
            continue
        key = (r.get('tanggal', ''), r['skenario'], r['heuristic_weight'], r['smooth_path'], r['mode'])
        grup.setdefault(key, []).append(r)
    out = []
    for key in sorted(grup):
        rs = grup[key]
        baris = {'tanggal': key[0], 'skenario': key[1], 'heuristic_weight': key[2],
                 'smooth_path': key[3], 'mode': key[4], 'jumlah_run': len(rs),
                 'tabrakan_ya': sum(1 for r in rs if r.get('tabrakan', '').lower() == 'ya')}
        for k in ANGKA:
            v = []
            for r in rs:
                try:
                    v.append(float(r[k]))
                except (ValueError, KeyError, TypeError):
                    pass
            if v:
                mean = sum(v) / len(v)
                sd = math.sqrt(sum((x - mean) ** 2 for x in v) / (len(v) - 1)) if len(v) > 1 else 0.0
                baris[k + '_mean'] = '%.4f' % mean
                baris[k + '_sd'] = '%.4f' % sd
            else:
                baris[k + '_mean'] = baris[k + '_sd'] = ''
        out.append(baris)
    kolom = ['tanggal', 'skenario', 'heuristic_weight', 'smooth_path', 'mode', 'jumlah_run', 'tabrakan_ya']
    for k in ANGKA:
        kolom += [k + '_mean', k + '_sd']
    return kolom, out


LAPORAN = [('Waktu pencarian (ms)', 'waktu_pencarian_ms'),
           ('Node dieksplorasi', 'node_dieksplorasi'),
           ('Panjang jalur (m)', 'panjang_jalur_m'),
           ('Jumlah waypoint', 'jumlah_waypoint'),
           ('Jumlah titik belok', 'jumlah_titik_belok'),
           ('Jarak min rintangan (m)', 'jarak_min_rintangan_m'),
           ('Waktu tempuh (s)', 'waktu_tempuh_s'),
           ('Jarak tempuh (m)', 'jarak_tempuh_aktual_m'),
           ('Posisi akhir X (m)', 'posisi_akhir_x'),
           ('Posisi akhir Y (m)', 'posisi_akhir_y'),
           ('Error posisi X (m)', 'error_x_m'),
           ('Error posisi Y (m)', 'error_y_m'),
           ('Kecepatan rata-rata (m/s)', 'kecepatan_rata_rata_mps'),
           ('Deteksi obstacle', 'deteksi_rintangan')]


def tulis_tabel_skenario(path, rows):
    """Tabel seperti TABLE 3 jurnal rujukan: baris = metrik, kolom = skenario,
    isi = rata-rata uji yang berhasil, dipisah per tanggal."""
    per_tgl = {}
    urut_tgl = []
    for r in rows:
        if r.get('status') not in ('sampai', 'diam'):
            continue
        t = r.get('tanggal', '')
        if t not in per_tgl:
            per_tgl[t] = ([], {})
            urut_tgl.append(t)
        urut, grup = per_tgl[t]
        key = (r['skenario'], r['mode'])
        if key not in grup:
            grup[key] = []
            urut.append(key)
        grup[key].append(r)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        w = csv.writer(f)
        for t in urut_tgl:
            urut, grup = per_tgl[t]
            w.writerow(['Tanggal ' + t] + ['%s (%s)' % k for k in urut])
            w.writerow(['Jumlah uji'] + [len(grup[k]) for k in urut])
            w.writerow(['Tabrakan (kali)'] + [sum(1 for r in grup[k] if r.get('tabrakan', '').lower() == 'ya')
                                              for k in urut])
            for label, kol in LAPORAN:
                isi = []
                for k in urut:
                    v = []
                    for r in grup[k]:
                        try:
                            v.append(float(r[kol]))
                        except (ValueError, KeyError, TypeError):
                            if kol == 'deteksi_rintangan' and k[1] == 'gerak':
                                v.append(0.0)
                    isi.append('%.3f' % (sum(v) / len(v)) if v else '')
                if any(isi):
                    w.writerow([label] + isi)
            w.writerow([])
        f.flush()
        os.fsync(f.fileno())
    os.rename(tmp, path)


def tulis_laporan(path, rows):
    """Tabel siap laporan: per skenario uji 1, 2, 3, ... lalu rata-rata & simpangan baku."""
    urutan, grup = [], {}
    for r in rows:
        if r.get('status') not in ('sampai', 'diam'):
            continue
        key = (r.get('tanggal', ''), r['skenario'], r['mode'])   # PER_TANGGAL
        if key not in grup:
            grup[key] = []
            urutan.append(key)
        grup[key].append(r)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        w = csv.writer(f)
        w.writerow(['Tanggal', 'Skenario', 'Mode', 'Uji ke-', 'Jam'] + [l for l, _ in LAPORAN])
        for key in urutan:
            rs = grup[key]
            for r in rs:
                w.writerow([key[0], key[1], key[2], r.get('uji_ke', ''), r.get('jam', '')]
                           + [r.get(k, '') for _, k in LAPORAN])
            for nama, fn in (('Rata-rata', 'mean'), ('Simpangan baku', 'sd')):
                isi = []
                for _, k in LAPORAN:
                    v = []
                    for r in rs:
                        try:
                            v.append(float(r[k]))
                        except (ValueError, KeyError, TypeError):
                            if k == 'deteksi_rintangan' and key[2] == 'gerak':
                                v.append(0.0)   # kosong = tidak ada obstacle
                    if not v:
                        isi.append('')
                        continue
                    m = sum(v) / len(v)
                    if fn == 'mean':
                        isi.append('%.3f' % m)
                    else:
                        isi.append('%.3f' % (math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1))
                                             if len(v) > 1 else 0.0))
                w.writerow([key[0], key[1], key[2], nama, ''] + isi)
            w.writerow([])
        f.flush()
        os.fsync(f.fileno())
    os.rename(tmp, path)


def tulis_aman(path, kolom, rows):
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        w = csv.DictWriter(f, fieldnames=kolom)
        w.writeheader()
        for r in rows:
            w.writerow(r)
        f.flush()
        os.fsync(f.fileno())
    os.rename(tmp, path)


class RunLogger(object):

    def __init__(self):
        d = os.path.expanduser(rospy.get_param('~data_dir', '~/astar_data'))
        if not os.path.isdir(d):
            os.makedirs(d)
        self.log_file = os.path.join(d, 'astar_run_log.csv')
        self.sum_file = os.path.join(d, 'astar_run_ringkasan.csv')
        self.lap_file = os.path.join(d, 'astar_tabel_laporan.csv')
        self.skn_file = os.path.join(d, 'astar_tabel_skenario.csv')
        self.follow = rospy.get_param('~follow', True)
        self.timeout = rospy.get_param('~timeout', 300.0)       # detik
        self.gap = rospy.get_param('~episode_gap', 2.0)         # jeda antar-deteksi rintangan (s)
        self.map_frame = rospy.get_param('~map_frame', 'map')
        self.base_frame = rospy.get_param('~base_frame', 'base_footprint')
        self.me = rospy.get_name()

        self.siapkan_file()
        self.run = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.cb_goal, queue_size=5)
        rospy.Subscriber('/rosout_agg', Log, self.cb_log, queue_size=200)
        rospy.Timer(rospy.Duration(0.1), self.cb_timer)
        rospy.on_shutdown(self.cb_shutdown)
        rospy.loginfo('Run logger siap (mode %s) -> %s',
                      'gerak' if self.follow else 'diam', self.log_file)

    # ---------------- file ----------------
    def siapkan_file(self):
        self.rows = []
        if os.path.exists(self.log_file) and os.path.getsize(self.log_file) > 0:
            with open(self.log_file) as f:
                r = csv.DictReader(f)
                if r.fieldnames == KOLOM:
                    self.rows = list(r)
                else:  # format lama -> simpan terpisah, jangan ditimpa
                    lama = self.log_file.replace('.csv', '_lama_%s.csv'
                                                 % datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
                    os.rename(self.log_file, lama)
                    rospy.logwarn('Run logger: format kolom berbeda, file lama disimpan ke %s', lama)
        if not self.rows:
            tulis_aman(self.log_file, KOLOM, [])

    def simpan_baris(self, row):
        with open(self.log_file, 'a') as f:
            csv.DictWriter(f, fieldnames=KOLOM).writerow(row)
            f.flush()
            os.fsync(f.fileno())
        self.rows.append(row)
        kolom, out = ringkas(self.rows)
        tulis_aman(self.sum_file, kolom, out)
        tulis_laporan(self.lap_file, self.rows)
        tulis_tabel_skenario(self.skn_file, self.rows)

    # ---------------- helper ----------------
    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame,
                                                rospy.Time(0), rospy.Duration(0.1))
        except tf2_ros.TransformException:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                euler_from_quaternion([q.x, q.y, q.z, q.w])[2])

    # ---------------- callbacks ----------------
    def cb_goal(self, msg):
        if self.run is not None:
            self.selesai('dibatalkan (goal baru)', rospy.Time.now())
        gx, gy = msg.pose.position.x, msg.pose.position.y
        p = self.pose()
        sx, sy = (p[0], p[1]) if p else (float('nan'), float('nan'))
        self.run = {
            't0': rospy.Time.now(), 'goal': (gx, gy), 'start': (sx, sy),
            'plan': None, 'replan': 0, 'obs': 0, 'obs_t': None, 'celah': float('inf'),
            'jarak': 0.0, 'last': (sx, sy) if p else None,
        }
        rospy.loginfo('Run logger: run %d dimulai, start (%.2f, %.2f) -> goal (%.2f, %.2f)',
                      len(self.rows) + 1, sx, sy, gx, gy)

    def cb_log(self, msg):
        if self.run is None or msg.name == self.me:
            return
        if msg.header.stamp < self.run['t0']:
            return  # sisa log dari goal sebelumnya
        text = msg.msg

        d = parse_astar(text)
        if d is not None:
            if self.run['plan'] is None:
                self.run['plan'] = d
                if d.get('sukses', 'true').lower() != 'true':
                    self.selesai('gagal (jalur tidak ditemukan)', msg.header.stamp)
                elif not self.follow:
                    self.selesai('diam', msg.header.stamp)
            else:
                self.run['replan'] += 1
            return

        c = parse_rintangan(text)
        if c is not None:
            t = msg.header.stamp.to_sec()
            if self.run['obs_t'] is None or t - self.run['obs_t'] > self.gap:
                self.run['obs'] += 1
            self.run['obs_t'] = t
            if not math.isnan(c):
                self.run['celah'] = min(self.run['celah'], c)
            return

        if 'goal tercapai' in text:
            self.selesai('sampai', msg.header.stamp)

    def cb_timer(self, _evt):
        r = self.run
        if r is None or not self.follow:
            return
        p = self.pose()
        if p is not None:
            if r['last'] is not None:
                step = math.hypot(p[0] - r['last'][0], p[1] - r['last'][1])
                if step < 0.5:  # abaikan lompatan koreksi AMCL
                    r['jarak'] += step
            r['last'] = (p[0], p[1])
        if (rospy.Time.now() - r['t0']).to_sec() > self.timeout:
            self.selesai('timeout', rospy.Time.now())

    def cb_shutdown(self):
        if self.run is not None:
            self.selesai('terputus (node dimatikan)', rospy.Time.now())

    # ---------------- akhir run ----------------
    def selesai(self, status, t_end):
        r, self.run = self.run, None
        if r is None:
            return
        plan = r['plan'] or {}
        sx, sy = r['start']
        gx, gy = r['goal']
        row = dict((k, '') for k in KOLOM)
        row.update({
            'run': len(self.rows) + 1,
            'tanggal': datetime.datetime.now().strftime('%Y-%m-%d'),
            'jam': datetime.datetime.now().strftime('%H:%M:%S'),
            'mode': 'gerak' if self.follow else 'diam',
            'status': status,
            'start_x': '%.3f' % sx, 'start_y': '%.3f' % sy,
            'goal_x': '%.3f' % gx, 'goal_y': '%.3f' % gy,
            'jarak_garis_lurus_m': '%.3f' % math.hypot(gx - sx, gy - sy),
            'jumlah_replan': r['replan'] if self.follow else '',
        })
        for k, kol in PETA.items():
            row[kol] = plan.get(k, '')
        if status in ('sampai', 'diam'):
            row['uji_ke'] = 1 + sum(1 for r in self.rows
                                    if r.get('tanggal') == row['tanggal'] and
                                    r.get('skenario') == row['skenario'] and
                                    r.get('mode') == row['mode'] and
                                    r.get('status') in ('sampai', 'diam'))
        if self.follow and status == 'sampai':
            row['waktu_tempuh_s'] = '%.2f' % (t_end - r['t0']).to_sec()
            row['jarak_tempuh_aktual_m'] = '%.3f' % r['jarak']
            p = self.pose()
            if p is not None:
                row['error_posisi_akhir_m'] = '%.3f' % math.hypot(gx - p[0], gy - p[1])
                row['posisi_akhir_x'] = '%.3f' % p[0]
                row['posisi_akhir_y'] = '%.3f' % p[1]
                row['error_x_m'] = '%.3f' % abs(gx - p[0])
                row['error_y_m'] = '%.3f' % abs(gy - p[1])
            dt_ = (t_end - r['t0']).to_sec()
            if dt_ > 0:
                row['kecepatan_rata_rata_mps'] = '%.3f' % (r['jarak'] / dt_)
        if r['obs'] > 0:  # kolom rintangan diisi hanya jika ada deteksi
            row['deteksi_rintangan'] = r['obs']
            if r['celah'] != float('inf'):
                row['celah_min_rintangan_m'] = '%.3f' % r['celah']
        try:
            self.simpan_baris(row)
        except (IOError, OSError) as e:
            rospy.logerr('Run logger: GAGAL menyimpan: %s', e)
            return
        rospy.loginfo('Run logger: run %s %s | cari %s ms | node %s | panjang %s m | '
                      'waypoint %s | belok %s | tempuh %s s | deteksi obstacle %s',
                      row['run'], status, row['waktu_pencarian_ms'], row['node_dieksplorasi'],
                      row['panjang_jalur_m'], row['jumlah_waypoint'], row['jumlah_titik_belok'],
                      row['waktu_tempuh_s'] or '-', row['deteksi_rintangan'] or '-')


if __name__ == '__main__':
    rospy.init_node('run_logger')
    RunLogger()
    rospy.spin()
