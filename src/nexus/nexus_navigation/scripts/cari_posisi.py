#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
cari_posisi.py v2 - Robot mencari posisinya sendiri di peta (global localization)
  rosrun nexus_navigation cari_posisi.py
  rosrun nexus_navigation cari_posisi.py _langkah_sudut:=3   (lebih teliti)
  rosrun nexus_navigation cari_posisi.py _pilih:=2           (pakai kandidat ke-2 bila [1] salah)
Jalankan setelah T1, T2, T3 aktif. Robot harus DIAM.
"""
from __future__ import print_function, division

import math
import sys
import time

import numpy as np


def dilasi(mask):
    out = mask.copy()
    out[1:, :] |= mask[:-1, :]
    out[:-1, :] |= mask[1:, :]
    out[:, 1:] |= mask[:, :-1]
    out[:, :-1] |= mask[:, 1:]
    out[1:, 1:] |= mask[:-1, :-1]
    out[:-1, :-1] |= mask[1:, 1:]
    out[1:, :-1] |= mask[:-1, 1:]
    out[:-1, 1:] |= mask[1:, :-1]
    return out


def medan_jarak(occ, level):
    dist = np.full(occ.shape, level, dtype=np.uint8)
    cur = occ.copy()
    dist[cur] = 0
    for k in range(1, level):
        nxt = dilasi(cur)
        baru = nxt & ~cur
        dist[baru] = k
        cur = nxt
    return dist


def skor(field, level, cx, cy, px, py):
    h, w = field.shape
    ix = cx[:, None] + px[None, :]
    iy = cy[:, None] + py[None, :]
    luar = (ix < 0) | (iy < 0) | (ix >= w) | (iy >= h)
    ix = np.clip(ix, 0, w - 1)
    iy = np.clip(iy, 0, h - 1)
    d = field[iy, ix].astype(np.float32)
    d[luar] = level
    return (1.0 - d / level).mean(axis=1)


def putar(xs, ys, th, res):
    c, s = math.cos(th), math.sin(th)
    return (np.round((c * xs - s * ys) / res).astype(np.int32),
            np.round((s * xs + c * ys) / res).astype(np.int32))


def cari(occ, free, res, xs, ys, langkah_pos=4, langkah_sudut_deg=5.0,
         jarak_min_dinding=0.20, top_k=25):
    lv_kasar, lv_halus = 6, 3
    f_kasar = medan_jarak(occ, lv_kasar)
    f_halus = medan_jarak(occ, lv_halus)
    jauh = int(math.ceil(jarak_min_dinding / res))
    ok = free & (f_kasar >= min(jauh, lv_kasar))
    cy, cx = np.nonzero(ok[::langkah_pos, ::langkah_pos])
    cx = (cx * langkah_pos).astype(np.int32)
    cy = (cy * langkah_pos).astype(np.int32)
    if cx.size == 0:
        return []
    sudut = np.radians(np.arange(0.0, 360.0, langkah_sudut_deg))
    calon = []
    for th in sudut:
        px, py = putar(xs, ys, th, res)
        sk = skor(f_kasar, lv_kasar, cx, cy, px, py)
        k = min(top_k, sk.size)
        idx = np.argpartition(-sk, k - 1)[:k]
        for i in idx:
            calon.append((float(sk[i]), int(cx[i]), int(cy[i]), float(th)))
    calon.sort(key=lambda t: -t[0])
    hasil = []
    r = langkah_pos
    dth = math.radians(langkah_sudut_deg)
    for (_, x0, y0, th0) in calon[:top_k * 3]:
        gx, gy = np.meshgrid(np.arange(x0 - r, x0 + r + 1), np.arange(y0 - r, y0 + r + 1))
        gx = gx.ravel().astype(np.int32)
        gy = gy.ravel().astype(np.int32)
        best = (-1.0, x0, y0, th0)
        for th in np.arange(th0 - dth, th0 + dth + 1e-9, math.radians(1.0)):
            px, py = putar(xs, ys, th, res)
            sk = skor(f_halus, lv_halus, gx, gy, px, py)
            i = int(np.argmax(sk))
            if sk[i] > best[0]:
                best = (float(sk[i]), int(gx[i]), int(gy[i]), float(th))
        hasil.append(best)
    hasil.sort(key=lambda t: -t[0])
    unik = []
    for h_ in hasil:
        dup = False
        for u in unik:
            dpos = math.hypot(h_[1] - u[1], h_[2] - u[2]) * res
            dsud = abs(math.atan2(math.sin(h_[3] - u[3]), math.cos(h_[3] - u[3])))
            if dpos < 0.5 and dsud < math.radians(30):
                dup = True
                break
        if not dup:
            unik.append(h_)
    return unik


def tembus(occ, res, cx, cy, th, xs, ys, sisa=0.25):
    h, w = occ.shape
    rr = np.hypot(xs, ys)
    c, s = math.cos(th), math.sin(th)
    ux = (c * xs - s * ys) / np.maximum(rr, 1e-6)
    uy = (s * xs + c * ys) / np.maximum(rr, 1e-6)
    kena = np.zeros(xs.size, dtype=bool)
    langkah = res * 0.5
    for d in np.arange(0.20, rr.max(), langkah):
        aktif = d < rr - sisa
        if not aktif.any():
            break
        ix = np.round(cx + d * ux / res).astype(np.int32)
        iy = np.round(cy + d * uy / res).astype(np.int32)
        ok = aktif & (ix >= 0) & (iy >= 0) & (ix < w) & (iy < h)
        kena[ok] |= occ[iy[ok], ix[ok]]
    return float(np.mean(kena))


def nilai_akhir(occ, res, kandidat, xs, ys, bobot=1.0):
    out = []
    for (sk, cx, cy, th) in kandidat:
        tb = tembus(occ, res, cx, cy, th, xs, ys)
        out.append((sk - bobot * tb, sk, tb, cx, cy, th))
    out.sort(key=lambda t: -t[0])
    return out


def persen_cocok(occ, res, cx, cy, th, xs, ys, tol=0.10):
    lv = max(1, int(math.ceil(tol / res))) + 1
    f = medan_jarak(occ, lv)
    px, py = putar(xs, ys, th, res)
    h, w = f.shape
    ix = cx + px
    iy = cy + py
    ok = (ix >= 0) & (iy >= 0) & (ix < w) & (iy < h)
    d = np.full(ix.shape, lv, dtype=np.int32)
    d[ok] = f[iy[ok], ix[ok]]
    return 100.0 * float(np.mean(d <= lv - 1))


def main():
    import rospy
    import tf2_ros
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from std_srvs.srv import Empty
    from tf.transformations import euler_from_quaternion, quaternion_from_euler

    rospy.init_node('cari_posisi', anonymous=True)
    langkah_sudut = rospy.get_param('~langkah_sudut', 5.0)
    langkah_pos = rospy.get_param('~langkah_posisi', 0.20)
    max_range = rospy.get_param('~max_range', 8.0)
    n_titik = rospy.get_param('~jumlah_titik', 120)
    base_frame = rospy.get_param('~base_frame', 'base_footprint')

    print('Mengambil peta ...')
    m = rospy.wait_for_message('/map', OccupancyGrid, timeout=15)
    res = m.info.resolution
    w, h = m.info.width, m.info.height
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    q = m.info.origin.orientation
    if abs(euler_from_quaternion([q.x, q.y, q.z, q.w])[2]) > 1e-3:
        print('PERINGATAN: origin peta berotasi, hasil bisa tidak tepat')
    data = np.array(m.data, dtype=np.int16).reshape(h, w)
    occ = data >= 65
    free = data == 0
    ys_, xs_ = np.nonzero(data >= 0)
    pad = 10
    x0, x1 = max(0, xs_.min() - pad), min(w, xs_.max() + pad + 1)
    y0, y1 = max(0, ys_.min() - pad), min(h, ys_.max() + pad + 1)
    occ_c, free_c = occ[y0:y1, x0:x1], free[y0:y1, x0:x1]

    print('Mengambil scan LiDAR (robot harus DIAM) ...')
    scan = rospy.wait_for_message('/scan', LaserScan, timeout=10)
    tfb = tf2_ros.Buffer()
    tf2_ros.TransformListener(tfb)
    try:
        t = tfb.lookup_transform(base_frame, scan.header.frame_id, rospy.Time(0), rospy.Duration(3.0))
        lx, ly = t.transform.translation.x, t.transform.translation.y
        r_ = t.transform.rotation
        lyaw = euler_from_quaternion([r_.x, r_.y, r_.z, r_.w])[2]
    except tf2_ros.TransformException as e:
        print('PERINGATAN: TF laser tidak ada (%s), dianggap di pusat robot' % e)
        lx = ly = lyaw = 0.0

    rng = np.array(scan.ranges, dtype=np.float64)
    ang = scan.angle_min + np.arange(rng.size) * scan.angle_increment
    ok = np.isfinite(rng) & (rng > max(scan.range_min, 0.15)) & (rng < min(scan.range_max, max_range))
    rng, ang = rng[ok], ang[ok]
    if rng.size < 30:
        print('GAGAL: titik scan terlalu sedikit (%d)' % rng.size)
        sys.exit(1)
    pilih = np.linspace(0, rng.size - 1, min(n_titik, rng.size)).astype(int)
    rng, ang = rng[pilih], ang[pilih]
    xs = lx + rng * np.cos(ang + lyaw)
    ys = ly + rng * np.sin(ang + lyaw)

    print('Mencari posisi di seluruh peta (%d titik scan, sudut tiap %.0f deg) ...'
          % (xs.size, langkah_sudut))
    t0 = time.time()
    hasil = cari(occ_c, free_c, res, xs, ys,
                 langkah_pos=max(1, int(round(langkah_pos / res))),
                 langkah_sudut_deg=langkah_sudut)
    if not hasil:
        print('GAGAL: tidak ada kandidat posisi')
        sys.exit(1)
    urut = nilai_akhir(occ_c, res, hasil[:10], xs, ys)
    print('Selesai dalam %.1f detik. Kandidat teratas:' % (time.time() - t0))
    for i, (na, sk_, tb_, cx_, cy_, th_) in enumerate(urut[:3]):
        print('  [%d] x=%7.2f  y=%7.2f  yaw=%6.1f deg  | cocok %.3f  sinar tembus dinding %4.1f %%  | nilai %.3f'
              % (i + 1, ox + (cx_ + x0 + 0.5) * res, oy + (cy_ + y0 + 0.5) * res,
                 math.degrees(math.atan2(math.sin(th_), math.cos(th_))), sk_, 100 * tb_, na))
    pilih = int(rospy.get_param('~pilih', 1))
    pilih = max(1, min(pilih, len(urut)))
    na, sk, tb, cx, cy, th = urut[pilih - 1]
    persen = persen_cocok(occ_c, res, cx, cy, th, xs, ys)
    gx = ox + (cx + x0 + 0.5) * res
    gy = oy + (cy + y0 + 0.5) * res
    print('POSISI DIPILIH [%d]: x=%.2f  y=%.2f  yaw=%.1f deg  | kecocokan scan %.1f %%'
          % (pilih, gx, gy, math.degrees(math.atan2(math.sin(th), math.cos(th))), persen))
    if pilih == 1 and len(urut) > 1 and urut[1][0] > urut[0][0] - 0.03:
        print('PERINGATAN: kandidat [2] hampir sama nilainya (ruangan mirip di dua tempat).')
        print('            Cek di RViz. Kalau [1] salah: rosrun nexus_navigation cari_posisi.py _pilih:=2')
    if persen < 70:
        print('PERINGATAN: kecocokan rendah (< 70 %). Robot mungkin di luar peta / banyak benda baru.')

    pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1, latch=True)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = rospy.Time.now()
    msg.pose.pose.position.x = gx
    msg.pose.pose.position.y = gy
    qq = quaternion_from_euler(0, 0, th)
    msg.pose.pose.orientation.x, msg.pose.pose.orientation.y = qq[0], qq[1]
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = qq[2], qq[3]
    msg.pose.covariance[0] = 0.04
    msg.pose.covariance[7] = 0.04
    msg.pose.covariance[35] = 0.03
    rospy.sleep(0.5)
    pub.publish(msg)
    print('Posisi dikirim ke AMCL. Merapatkan AMCL (robot tetap diam) ...')
    rospy.sleep(1.0)
    try:
        rospy.wait_for_service('/request_nomotion_update', timeout=10)
        srv = rospy.ServiceProxy('/request_nomotion_update', Empty)
        for _ in range(40):
            srv()
            rospy.sleep(0.15)
        a = rospy.wait_for_message('/amcl_pose', PoseWithCovarianceStamped, timeout=5)
        c = a.pose.covariance
        print('Lokalisasi selesai. Ketidakpastian: x=%.3f m, y=%.3f m, yaw=%.1f deg'
              % (math.sqrt(c[0]), math.sqrt(c[7]), math.degrees(math.sqrt(c[35]))))
        print('Cek: rosrun nexus_navigation scan_map_check.py')
    except Exception as e:  # noqa
        print('PERINGATAN: gagal merapatkan AMCL (%s)' % e)


if __name__ == '__main__':
    main()
