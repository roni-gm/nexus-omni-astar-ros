#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
tampilan_nav.py v3.1 - tampilan RViz navigasi A* Nexus Omni (HANYA TAMPILAN)
  /peta_rintangan OccupancyGrid  (RViz Map, Color Scheme: costmap)
     merah = dinding + rintangan DIAM (tanpa gerak 15 s), oranye = BERGERAK
     jejak benda bergerak hilang 1 s; rintangan diam saat uji DISIMPAN sampai goal baru
  /nav_tampilan MarkerArray  START, GOAL, info robot, error X/Y saat sampai
  /jalur_awal   Path         jalur A* pertama (tidak hilang)
  /jejak_robot  Path         lintasan robot sebenarnya
"""
from __future__ import print_function, division

import math
import collections

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import OccupancyGrid, Path
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from tf.transformations import euler_from_quaternion

MERAH, ORANYE, KUNING = 128, 191, 254


def offset_lingkaran(r):
    out = []
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            d = math.hypot(dx, dy)
            if d <= r:
                out.append((dx, dy, d))
    return out


def jarak_dari_mask(mask, offs, r):
    h, w = mask.shape
    pad = np.pad(mask, r, mode='constant', constant_values=False)
    dist = np.full(mask.shape, np.inf, dtype=np.float32)
    for dx, dy, d in offs:
        geser = pad[r - dy:r - dy + h, r - dx:r - dx + w]
        dist[geser] = np.minimum(dist[geser], d)
    return dist


def jarak_dari_sel(shape, xs, ys, offs):
    dist = np.full(shape, np.inf, dtype=np.float32)
    if len(xs) == 0:
        return dist
    xs = np.asarray(xs)
    ys = np.asarray(ys)
    o = np.array(offs, dtype=np.float32)
    X = (xs[:, None] + o[None, :, 0].astype(int)).ravel()
    Y = (ys[:, None] + o[None, :, 1].astype(int)).ravel()
    D = np.tile(o[:, 2], len(xs))
    ok = (X >= 0) & (Y >= 0) & (X < shape[1]) & (Y < shape[0])
    np.minimum.at(dist, (Y[ok], X[ok]), D[ok])
    return dist


def nilai_warna(dist, r, awal):
    val = np.zeros(dist.shape, dtype=np.int16)
    m = dist <= r
    val[m] = np.round(awal + (KUNING - awal) * dist[m] / float(r)).astype(np.int16)
    return val


def dilasi(mask, r):
    if r <= 0:
        return mask.copy()
    h, w = mask.shape
    pad = np.pad(mask, r, mode='constant', constant_values=False)
    out = np.zeros_like(mask)
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                out |= pad[r + dy:r + dy + h, r + dx:r + dx + w]
    return out


def kelompokkan(sel, r=3):
    sisa = set(sel)
    hasil = []
    while sisa:
        awal = sisa.pop()
        antrian = collections.deque([awal])
        grup = [awal]
        while antrian:
            cx, cy = antrian.popleft()
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    n = (cx + dx, cy + dy)
                    if n in sisa:
                        sisa.remove(n)
                        antrian.append(n)
                        grup.append(n)
        hasil.append(grup)
    return hasil


class PelacakRintangan(object):

    def __init__(self, shape, t_diam=15.0, t_lupa=20.0, min_sel=3,
                 tol_sel=2, min_gerak=3, t_hilang_gerak=1.0):
        self.t_diam = t_diam
        self.t_hilang_gerak = t_hilang_gerak
        self.t_lupa = t_lupa
        self.min_sel = min_sel
        self.tol = tol_sel
        self.min_gerak = min_gerak
        self.sel = {}
        self.t_bebas = np.full(shape, -1e9, dtype=np.float64)
        self.t_gerak = np.full(shape, -1e9, dtype=np.float64)

    def grid(self, cells, shape):
        g = np.zeros(shape, dtype=bool)
        if cells:
            xs = np.fromiter((c[0] for c in cells), dtype=int, count=len(cells))
            ys = np.fromiter((c[1] for c in cells), dtype=int, count=len(cells))
            g[ys, xs] = True
        return g

    def perbarui(self, kena, bebas, now):
        shape = bebas.shape
        dekat_kena = dilasi(self.grid(kena, shape), self.tol)
        grid_lama = self.grid(list(self.sel.keys()), shape)
        dekat_lama = dilasi(grid_lama, self.tol)
        sekitar_lama = dilasi(grid_lama, 6)
        peristiwa = []

        for c in list(self.sel.keys()):
            if bebas[c[1], c[0]] and not dekat_kena[c[1], c[0]]:
                peristiwa.append(c)
                del self.sel[c]

        for c in kena:
            if c not in self.sel:
                if (not dekat_lama[c[1], c[0]] and
                        now - self.t_bebas[c[1], c[0]] < 2.0):
                    peristiwa.append(c)
                self.sel[c] = [now, now, 2 if sekitar_lama[c[1], c[0]] else 1]
            else:
                self.sel[c][1] = now
                self.sel[c][2] += 1

        self.t_bebas[bebas & ~dekat_kena] = now
        for grup in kelompokkan(peristiwa, 4):
            if len(grup) >= self.min_gerak:
                for c in grup:
                    self.t_gerak[c[1], c[0]] = now

        area_gerak = dilasi((now - self.t_gerak) < self.t_diam, 8)
        for c in list(self.sel.keys()):
            umur_lihat = now - self.sel[c][1]
            if umur_lihat > self.t_lupa or (umur_lihat > self.t_hilang_gerak and
                                            (area_gerak[c[1], c[0]] or self.sel[c][2] < 2)):
                del self.sel[c]

    def pisah(self, now, cepat=False, t_cepat=3.0):
        diam, gerak = [], []
        h, w = self.t_gerak.shape
        m = 6
        for grup in kelompokkan(self.sel.keys()):
            if len(grup) < self.min_sel:
                continue
            if max(self.sel[c][2] for c in grup) < 2:
                continue
            xs = [c[0] for c in grup]
            ys = [c[1] for c in grup]
            x0, x1 = max(0, min(xs) - m), min(w, max(xs) + m + 1)
            y0, y1 = max(0, min(ys) - m), min(h, max(ys) + m + 1)
            gerak_akhir = self.t_gerak[y0:y1, x0:x1].max()
            awal = min(self.sel[c][0] for c in grup)
            umur = now - awal
            tak_pernah_gerak = now - gerak_akhir >= self.t_diam
            if cepat and tak_pernah_gerak and umur >= t_cepat:
                diam.extend(grup)
            elif umur >= self.t_diam and now - gerak_akhir >= self.t_diam:
                diam.extend(grup)
            else:
                for c in grup:
                    if now - self.sel[c][1] > self.t_hilang_gerak:
                        del self.sel[c]
                    else:
                        gerak.append(c)
        return diam, gerak


def warna(r, g, b, a=1.0):
    return ColorRGBA(r, g, b, a)


def yaw_dari(q):
    return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]


class TampilanNav(object):

    def __init__(self):
        self.frame = rospy.get_param('~map_frame', 'map')
        self.base = rospy.get_param('~base_frame', 'base_footprint')
        self.radius_aman = (rospy.get_param('~robot_radius', 0.33) +
                            rospy.get_param('~safety_margin', 0.05))
        self.jarak_dinding = rospy.get_param('~jarak_dinding', 0.25)
        self.jangkauan = rospy.get_param('~jangkauan_max', 6.0)
        self.t_diam = rospy.get_param('~t_diam', 15.0)
        self.t_diam_uji = rospy.get_param('~t_diam_uji', 3.0)
        self.tol_gerak = rospy.get_param('~toleransi_gerak', 0.10)
        self.pelacak = None
        self.peta = None
        self.scan = None
        self.path_terakhir = None
        self.tersimpan = set()
        self.tf_buf = tf2_ros.Buffer()
        self.tf_lis = tf2_ros.TransformListener(self.tf_buf)
        self.reset_goal(None)

        self.pub_grid = rospy.Publisher('/peta_rintangan', OccupancyGrid, queue_size=1, latch=True)
        self.pub_tamp = rospy.Publisher('/nav_tampilan', MarkerArray, queue_size=1, latch=True)
        self.pub_awal = rospy.Publisher('/jalur_awal', Path, queue_size=1, latch=True)
        self.pub_jejak = rospy.Publisher('/jejak_robot', Path, queue_size=1, latch=True)

        rospy.Subscriber('/map', OccupancyGrid, self.cb_map, queue_size=1)
        rospy.Subscriber('/scan', LaserScan, self.cb_scan, queue_size=1)
        rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.cb_goal, queue_size=1)
        rospy.Subscriber('/astar_path', Path, self.cb_path, queue_size=1)
        rospy.Subscriber('/rosout_agg', Log, self.cb_log, queue_size=20)

        rospy.Timer(rospy.Duration(rospy.get_param('~periode_rintangan', 0.5)), self.loop_rintangan)
        rospy.Timer(rospy.Duration(0.1), self.loop_tampilan)
        rospy.loginfo('tampilan_nav v3.3: siap (radius warna %.2f m, filter dinding %.2f m, diam setelah %.0f s tanpa gerak)',
                      self.radius_aman, self.jarak_dinding, self.t_diam)

    def reset_goal(self, goal):
        self.goal = goal
        self.start = None
        self.t_mulai = None
        self.t_selesai = None
        self.jarak = 0.0
        self.n_path = 0
        self.t_replan = -10.0
        self.hasil = None
        self.tersimpan = set()
        self.jejak = Path()
        self.jejak.header.frame_id = self.frame

    def cb_map(self, msg):
        info = msg.info
        res = info.resolution
        data = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        r = int(math.ceil(self.radius_aman / res))
        ys_, xs_ = np.nonzero(data >= 0)
        pad = r + 2
        x0, x1 = max(0, xs_.min() - pad), min(info.width, xs_.max() + pad + 1)
        y0, y1 = max(0, ys_.min() - pad), min(info.height, ys_.max() + pad + 1)
        d = data[y0:y1, x0:x1]
        occ = d > 50
        offs = offset_lingkaran(r)
        val_dinding = nilai_warna(jarak_dari_mask(occ, offs, r), r, MERAH)
        rd = int(round(self.jarak_dinding / res))

        g = OccupancyGrid()
        g.header.frame_id = self.frame
        g.info.resolution = res
        g.info.width = x1 - x0
        g.info.height = y1 - y0
        g.info.origin.position.x = info.origin.position.x + x0 * res
        g.info.origin.position.y = info.origin.position.y + y0 * res
        g.info.origin.orientation.w = 1.0

        self.peta = {
            'res': res, 'r': r, 'offs': offs, 'grid': g,
            'ox': g.info.origin.position.x, 'oy': g.info.origin.position.y,
            'w': g.info.width, 'h': g.info.height,
            'bebas': d == 0,
            'dekat_dinding': dilasi(occ, rd),
            'val_dinding': val_dinding,
        }
        self.pelacak = PelacakRintangan((g.info.height, g.info.width), self.t_diam,
                                        tol_sel=max(1, int(round(self.tol_gerak / res))),
                                        t_hilang_gerak=rospy.get_param('~t_hilang_gerak', 1.0))
        self.terbit_grid(val_dinding)
        rospy.loginfo('tampilan_nav v3: peta %dx%d sel, gradasi %d sel', g.info.width, g.info.height, r)

    def terbit_grid(self, val):
        g = self.peta['grid']
        g.header.stamp = rospy.Time.now()
        v = val.astype(np.int16)
        v[v >= 128] -= 256
        g.data = v.astype(np.int8).ravel().tolist()
        self.pub_grid.publish(g)

    def cb_scan(self, msg):
        self.scan = msg

    def cb_goal(self, msg):
        g = (msg.pose.position.x, msg.pose.position.y)
        self.reset_goal(g)
        pose = self.pose_robot()
        if pose:
            self.start = (pose[0], pose[1])
        self.t_mulai = rospy.get_time()
        self.pub_awal.publish(Path(header=msg.header))
        self.pub_jejak.publish(self.jejak)
        lp = self.path_terakhir
        if lp and self.t_mulai - lp[0] < 1.0 and self.ujung_di_goal(lp[1]):
            self.cb_path(lp[1])

    def ujung_di_goal(self, msg):
        e = msg.poses[-1].pose.position
        return math.hypot(e.x - self.goal[0], e.y - self.goal[1]) < 0.3

    def cb_path(self, msg):
        if msg.poses:
            self.path_terakhir = (rospy.get_time(), msg)
        if self.goal is None or not msg.poses or not self.ujung_di_goal(msg):
            return
        self.n_path += 1
        if self.n_path == 1:
            self.pub_awal.publish(msg)
        else:
            self.t_replan = rospy.get_time()

    def cb_log(self, msg):
        if self.goal is None or self.t_selesai is not None:
            return
        if 'goal tercapai' in msg.msg:
            self.selesai()

    def selesai(self):
        self.t_selesai = rospy.get_time()
        pose = self.pose_robot()
        if pose and self.goal:
            ex = abs(pose[0] - self.goal[0])
            ey = abs(pose[1] - self.goal[1])
            self.hasil = (ex, ey, self.t_selesai - self.t_mulai, self.jarak)

    def pose_robot(self):
        try:
            t = self.tf_buf.lookup_transform(self.frame, self.base, rospy.Time(0), rospy.Duration(0.1))
        except Exception:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_dari(tr.rotation)

    def loop_rintangan(self, _ev):
        if self.peta is None or self.scan is None:
            return
        scan = self.scan
        try:
            t = self.tf_buf.lookup_transform(self.frame, scan.header.frame_id,
                                             rospy.Time(0), rospy.Duration(0.1))
        except Exception:
            return
        tx, ty = t.transform.translation.x, t.transform.translation.y
        yaw = yaw_dari(t.transform.rotation)

        r = np.array(scan.ranges, dtype=np.float32)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        valid = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
        ujung = np.minimum(r[valid] - 0.10, self.jangkauan)
        a_all = a[valid]
        ok = valid & (r <= self.jangkauan)
        r, a = r[ok], a[ok]
        x = tx + r * np.cos(a + yaw)
        y = ty + r * np.sin(a + yaw)

        p = self.peta
        cx = np.floor((x - p['ox']) / p['res']).astype(int)
        cy = np.floor((y - p['oy']) / p['res']).astype(int)
        dalam = (cx >= 0) & (cx < p['w']) & (cy >= 0) & (cy < p['h'])
        cx, cy = cx[dalam], cy[dalam]
        baru = p['bebas'][cy, cx] & ~p['dekat_dinding'][cy, cx]
        sel = set(zip(cx[baru].tolist(), cy[baru].tolist()))

        bebas = np.zeros((p['h'], p['w']), dtype=bool)
        langkah = p['res'] * 0.7
        for d in np.arange(0.15, ujung.max() if ujung.size else 0.0, langkah):
            aktif = d < ujung
            if not aktif.any():
                break
            ex = np.floor((tx + d * np.cos(a_all[aktif] + yaw) - p['ox']) / p['res']).astype(int)
            ey = np.floor((ty + d * np.sin(a_all[aktif] + yaw) - p['oy']) / p['res']).astype(int)
            ok2 = (ex >= 0) & (ex < p['w']) & (ey >= 0) & (ey < p['h'])
            bebas[ey[ok2], ex[ok2]] = True

        now = rospy.get_time()
        self.pelacak.perbarui(sel, bebas, now)
        uji = self.goal is not None and self.t_selesai is None
        diam, gerak = self.pelacak.pisah(now, uji, self.t_diam_uji)
        if self.goal is not None:
            self.tersimpan.update(diam)
        semua_diam = self.tersimpan.union(diam)
        gerak = [c for c in gerak if c not in semua_diam]

        shape = (p['h'], p['w'])
        val = p['val_dinding'].copy()
        for kumpulan, awal in ((semua_diam, MERAH), (gerak, ORANYE)):
            if not kumpulan:
                continue
            xs = [c[0] for c in kumpulan]
            ys = [c[1] for c in kumpulan]
            v = nilai_warna(jarak_dari_sel(shape, xs, ys, p['offs']), p['r'], awal)
            isi = v > 0
            val[isi] = np.where(val[isi] > 0, np.minimum(val[isi], v[isi]), v[isi])
        self.terbit_grid(val)

    def loop_tampilan(self, _ev):
        if self.goal is None:
            return
        pose = self.pose_robot()
        now = rospy.get_time()
        if pose and self.t_selesai is None:
            if self.jejak.poses:
                q = self.jejak.poses[-1].pose.position
                d = math.hypot(pose[0] - q.x, pose[1] - q.y)
            else:
                d = 1.0
            if d >= 0.02:
                if self.jejak.poses:
                    self.jarak += d
                ps = PoseStamped()
                ps.header.frame_id = self.frame
                ps.pose.position.x, ps.pose.position.y = pose[0], pose[1]
                ps.pose.orientation.z = math.sin(pose[2] / 2)
                ps.pose.orientation.w = math.cos(pose[2] / 2)
                self.jejak.poses.append(ps)
                self.jejak.header.stamp = rospy.Time.now()
                self.pub_jejak.publish(self.jejak)
        self.pub_tamp.publish(self.marker_tampilan(pose, now))

    def marker_tampilan(self, pose, now):
        arr = MarkerArray()
        stamp = rospy.Time.now()

        def baru(ns, tipe, x, y, z):
            m = Marker()
            m.header.frame_id = self.frame
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, 0, tipe, Marker.ADD
            m.pose.position = Point(x, y, z)
            m.pose.orientation.w = 1.0
            return m

        def titik(ns, xy, c, label):
            if xy is None:
                return
            bola = baru(ns, Marker.CYLINDER, xy[0], xy[1], 0.05)
            bola.scale.x = bola.scale.y = 0.25
            bola.scale.z = 0.10
            bola.color = c
            teks = baru(ns + '_teks', Marker.TEXT_VIEW_FACING, xy[0], xy[1], 0.40)
            teks.scale.z = 0.25
            teks.color = c
            teks.text = '%s (%.2f, %.2f)' % (label, xy[0], xy[1])
            arr.markers.extend([bola, teks])

        titik('start', self.start, warna(0.1, 0.85, 0.1), 'START')
        titik('goal', self.goal, warna(0.15, 0.45, 1.0), 'GOAL')

        if pose:
            if self.t_selesai is not None:
                status, waktu = 'SAMPAI', self.t_selesai - self.t_mulai
            else:
                status = 'REPLAN' if now - self.t_replan < 1.5 else 'BERJALAN'
                waktu = now - self.t_mulai
            info = baru('info', Marker.TEXT_VIEW_FACING, pose[0], pose[1], 0.70)
            info.scale.z = 0.18
            info.color = warna(1, 1, 1)
            info.text = '%s | %.1f s | %.2f m | replan %d' % (
                status, waktu, self.jarak, max(0, self.n_path - 1))
            arr.markers.append(info)

        if self.hasil:
            ex, ey, t, d = self.hasil
            h = baru('hasil', Marker.TEXT_VIEW_FACING, self.goal[0], self.goal[1], 0.85)
            h.scale.z = 0.18
            h.color = warna(1.0, 1.0, 0.3)
            h.text = 'Error X %.3f m | Error Y %.3f m\n%.1f s | %.2f m' % (ex, ey, t, d)
            arr.markers.append(h)
        return arr


if __name__ == '__main__':
    rospy.init_node('tampilan_nav')
    TampilanNav()
    rospy.spin()
