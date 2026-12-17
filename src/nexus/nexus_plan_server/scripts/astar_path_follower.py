#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
astar_path_follower.py - Pengikut jalur /astar_path untuk robot omni (ROS Melodic)

Membaca /astar_path (frame map), posisi robot dari TF map -> base_footprint,
lalu mengirim /cmd_vel (vx, vy, wz):
 1. Omni murni: robot TIDAK berputar; arah hadap saat goal diberikan dikunci,
    robot bergeser maju/samping/diagonal mengikuti jalur (align_start=false).
 2. Arah hadap DIKUNCI selama berjalan (robot tidak berputar, hanya bergeser
    maju/samping/diagonal), sehingga pembacaan LiDAR/AMCL stabil.
 3. Melambat menjelang belokan dan berhenti jika ada rintangan dekat (/scan).
"""
from __future__ import print_function

import math

import numpy as np

import rospy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path, OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf.transformations import euler_from_quaternion


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]


def compute_cmd(rx, ry, ryaw, path_xy, hold_yaw, goal_yaw, idx, p):
    """Hitung (vx, vy, wz, idx_baru, selesai) di frame robot.
    hold_yaw : arah hadap yang DIKUNCI selama robot berjalan
    goal_yaw : arah hadap akhir (dipakai hanya jika p['rotate_at_goal'] True)"""
    n = len(path_xy)
    gx, gy = path_xy[-1]
    dist_goal = math.hypot(gx - rx, gy - ry)
    at_goal = dist_goal < p['xy_tol']

    target_yaw = goal_yaw if (at_goal and p['rotate_at_goal']) else hold_yaw
    yaw_err = wrap(target_yaw - ryaw)

    if at_goal and abs(yaw_err) < p['yaw_tol']:
        return 0.0, 0.0, 0.0, idx, True

    # Indeks titik jalur terdekat (hanya maju)
    best, best_d = idx, float('inf')
    for i in range(idx, min(n, idx + 60)):
        d = math.hypot(path_xy[i][0] - rx, path_xy[i][1] - ry)
        if d < best_d:
            best, best_d = i, d
    idx = best

    # Titik lookahead
    tx, ty, ti = gx, gy, n - 1
    for i in range(idx, n):
        if math.hypot(path_xy[i][0] - rx, path_xy[i][1] - ry) >= p['lookahead']:
            tx, ty, ti = path_xy[i][0], path_xy[i][1], i
            break

    # Kecepatan translasi: melambat dekat goal dan menjelang belokan
    if at_goal:
        v = 0.0
    else:
        v = min(p['max_vel'], p['k_v'] * dist_goal)
        j = min(n - 1, ti + int(p['turn_look'] / max(p['path_res'], 1e-3)))
        a1 = math.atan2(ty - ry, tx - rx)
        a2 = math.atan2(path_xy[j][1] - ty, path_xy[j][0] - tx) if j > ti else a1
        turn = abs(wrap(a2 - a1))
        v *= max(p['turn_slow_min'], 1.0 - turn / math.pi * 2.0)
        v = max(v, p['min_vel'])

    dx, dy = tx - rx, ty - ry
    if math.hypot(dx, dy) > 1e-6 and v > 0.0:
        # Arah di frame map -> frame robot (omni: vx dan vy bersamaan)
        ang = math.atan2(dy, dx) - ryaw
        vx = v * math.cos(ang)
        vy = v * math.sin(ang)
    else:
        vx = vy = 0.0

    # Koreksi arah hadap (P): menahan robot agar tidak ikut berputar
    wz = max(-p['max_wz'], min(p['max_wz'], p['k_w'] * yaw_err))
    if abs(yaw_err) < p['yaw_deadband']:
        wz = 0.0

    return vx, vy, wz, idx, False


class AStarPathFollower(object):

    def __init__(self):
        self.p = {
            'lookahead': rospy.get_param('~lookahead', 0.30),
            'max_vel': rospy.get_param('~max_vel', 0.15),
            'min_vel': rospy.get_param('~min_vel', 0.06),
            'k_v': rospy.get_param('~k_v', 1.2),
            'max_wz': rospy.get_param('~max_wz', 0.3),
            'k_w': rospy.get_param('~k_w', 2.0),
            'rotate_at_goal': rospy.get_param('~rotate_at_goal', False),
            'yaw_deadband': math.radians(rospy.get_param('~yaw_deadband_deg', 1.0)),
            'turn_look': rospy.get_param('~turn_look', 0.30),
            'path_res': rospy.get_param('~path_resolution', 0.05),
            'turn_slow_min': rospy.get_param('~turn_slow_min', 0.6),
            'xy_tol': rospy.get_param('~xy_tolerance', 0.05),
            'yaw_tol': rospy.get_param('~yaw_tolerance', 0.15),
        }
        # Sebelum jalan: putar di tempat agar DEPAN robot (2 roda depan)
        # searah jalur, lalu arah hadap dikunci selama berjalan.
        self.align_start = rospy.get_param('~align_start', False)
        # Sisi robot yang dianggap DEPAN saat menyejajarkan dengan jalur:
        # 0 = depan asli (sumbu x base_footprint), 180 = sisi belakang.
        self.arah_depan = math.radians(rospy.get_param('~arah_depan_deg', 0.0))
        self.align_dist = rospy.get_param('~align_distance', 0.40)
        self.align_tol = math.radians(rospy.get_param('~align_tolerance_deg', 4.0))
        # Cek rintangan DI SEPANJANG JALUR di depan (bukan kerucut), sehingga
        # dinding di samping/ujung tikungan tidak membuat robot berhenti.
        self.robot_radius = rospy.get_param('~robot_radius', 0.33)
        self.check_dist = rospy.get_param('~check_distance', 0.80)   # panjang jalur yang dicek (m)
        self.stop_margin = rospy.get_param('~stop_margin', 0.02)    # berhenti jika celah < radius+ini
        self.slow_margin = rospy.get_param('~slow_margin', 0.05)    # melambat jika celah < radius+ini
        self.stop_dist = self.robot_radius + self.stop_margin
        self.ignore_dist = rospy.get_param('~ignore_distance', 0.25)
        self.rate_hz = rospy.get_param('~rate', 20.0)
        self.map_frame = rospy.get_param('~map_frame', 'map')
        self.base_frame = rospy.get_param('~base_frame', 'base_footprint')

        # Ketelitian di goal: berhenti, rapatkan AMCL, lalu koreksi pelan (maks N kali)
        self.settle_max = rospy.get_param('~settle_attempts', 3)
        self.settle_updates = rospy.get_param('~settle_updates', 15)
        self.settle_vel = rospy.get_param('~settle_velocity', 0.08)
        self.settle_count = 0
        self.goal_xy = None
        self.path_xy = []
        self.goal_yaw = 0.0
        self.hold_yaw = None
        self.idx = 0
        self.active = False
        self.scan = None
        self.laser_tf = None  # (x, y, yaw) laser di frame base

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        rospy.Subscriber('/astar_path', Path, self.cb_path, queue_size=1)
        rospy.Subscriber('/scan', LaserScan, self.cb_scan, queue_size=1)
        self.peta = None
        rospy.Subscriber('/map', OccupancyGrid, self.cb_map, queue_size=1)
        rospy.on_shutdown(self.stop)

        rospy.loginfo('A* path follower siap (max_vel=%.2f m/s, lookahead=%.2f m, align_start=%s)',
                      self.p['max_vel'], self.p['lookahead'], self.align_start)

    # ---------------- callbacks ----------------
    def cb_path(self, msg):
        if len(msg.poses) < 2:
            self.active = False
            self.path_xy = []
            self.stop()
            rospy.logwarn('Follower: jalur kosong, robot berhenti')
            return
        self.path_xy = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.goal_yaw = yaw_of(msg.poses[-1].pose.orientation)
        self.idx = 0
        gx, gy = self.path_xy[-1]
        sama = (self.goal_xy is not None and self.hold_yaw is not None and
                math.hypot(gx - self.goal_xy[0], gy - self.goal_xy[1]) < 0.15)
        if not sama:
            self.hold_yaw = None   # goal baru: arah ditentukan ulang saat loop pertama
            self.settle_count = 0
        self.goal_xy = (gx, gy)
        self.active = True
        rospy.loginfo('Follower: jalur baru %d titik, mulai bergerak', len(self.path_xy))

    def cb_scan(self, msg):
        self.scan = msg

    def cb_map(self, msg):
        d = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        occ = d >= 65
        h, w = occ.shape
        r = int(round(0.15 / msg.info.resolution))
        pad = np.pad(occ, r, mode='constant')
        dekat = np.zeros_like(occ)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    dekat |= pad[r + dy:r + dy + h, r + dx:r + dx + w]
        self.peta = (msg.info.resolution, msg.info.origin.position.x,
                     msg.info.origin.position.y, w, h, (d == 0) & ~dekat)

    def titik_baru(self, wx, wy):
        if self.peta is None:
            return True
        res, ox, oy, w, h, baru = self.peta
        cx = int((wx - ox) / res)
        cy = int((wy - oy) / res)
        if cx < 0 or cy < 0 or cx >= w or cy >= h:
            return False
        return bool(baru[cy, cx])

    # ---------------- helper ----------------
    def stop(self):
        self.cmd_pub.publish(Twist())

    def rapatkan(self):
        """Paksa AMCL memperbarui posisi saat robot diam di dekat goal."""
        try:
            rospy.wait_for_service('/request_nomotion_update', timeout=1.0)
            srv = rospy.ServiceProxy('/request_nomotion_update', Empty)
            for _ in range(self.settle_updates):
                srv()
                rospy.sleep(0.1)
        except (rospy.ROSException, rospy.ServiceException):
            rospy.sleep(1.0)

    def robot_pose(self):
        t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame,
                                            rospy.Time(0), rospy.Duration(0.2))
        tr = t.transform.translation
        return tr.x, tr.y, yaw_of(t.transform.rotation)

    def path_clearance(self, rx, ry, ryaw):
        """Celah minimum (m) antara titik LiDAR dan jalur di depan robot
        sepanjang check_distance. inf jika tidak ada titik dekat jalur."""
        if self.scan is None:
            return float('inf')
        if self.laser_tf is None:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame,
                                                    self.scan.header.frame_id,
                                                    rospy.Time(0), rospy.Duration(0.2))
                self.laser_tf = (t.transform.translation.x, t.transform.translation.y,
                                 yaw_of(t.transform.rotation))
            except tf2_ros.TransformException:
                return float('inf')
        # titik jalur di depan robot
        ahead = [(rx, ry)]
        acc = 0.0
        for i in range(self.idx, len(self.path_xy)):
            px, py = self.path_xy[i]
            acc += math.hypot(px - ahead[-1][0], py - ahead[-1][1])
            ahead.append((px, py))
            if acc >= self.check_dist:
                break
        lx, ly, lyaw = self.laser_tf
        c, s_ = math.cos(ryaw), math.sin(ryaw)
        reach = self.check_dist + self.robot_radius + self.slow_margin
        best = float('inf')
        a = self.scan.angle_min
        for r in self.scan.ranges:
            if self.ignore_dist < r < reach:
                bx = lx + r * math.cos(a + lyaw)          # frame robot
                by = ly + r * math.sin(a + lyaw)
                wx = rx + c * bx - s_ * by                 # frame map
                wy = ry + s_ * bx + c * by
                if not self.titik_baru(wx, wy):
                    a += self.scan.angle_increment
                    continue
                for (px, py) in ahead:
                    d = math.hypot(wx - px, wy - py)
                    if d < best:
                        best = d
            a += self.scan.angle_increment
        return best

    # ---------------- loop ----------------
    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            if self.active and self.path_xy:
                try:
                    rx, ry, ryaw = self.robot_pose()
                except tf2_ros.TransformException as e:
                    rospy.logwarn_throttle(2.0, 'Follower: posisi robot tidak tersedia: %s', e)
                    self.stop()
                    rate.sleep()
                    continue

                if self.hold_yaw is None:
                    if self.align_start:
                        # arah garis lurus dari robot ke goal
                        tx, ty = self.path_xy[-1]
                        target = wrap(math.atan2(ty - ry, tx - rx) - self.arah_depan)
                        err = wrap(target - ryaw)
                        if abs(err) > self.align_tol:
                            cmd = Twist()
                            cmd.angular.z = max(-self.p['max_wz'],
                                                min(self.p['max_wz'], 1.5 * err))
                            if abs(cmd.angular.z) < 0.12:
                                cmd.angular.z = math.copysign(0.12, err)
                            self.cmd_pub.publish(cmd)
                            rospy.loginfo_throttle(1.0, 'Follower: menyejajarkan depan robot '
                                                   'dengan jalur (sisa %.1f deg)', math.degrees(err))
                            rate.sleep()
                            continue
                        self.stop()
                        self.hold_yaw = target
                    else:
                        self.hold_yaw = ryaw
                    rospy.loginfo('Follower: arah hadap dikunci %.1f deg',
                                  math.degrees(self.hold_yaw))

                vx, vy, wz, self.idx, done = compute_cmd(
                    rx, ry, ryaw, self.path_xy, self.hold_yaw, self.goal_yaw, self.idx, self.p)

                if done:
                    self.stop()
                    if self.settle_count < self.settle_max:
                        self.settle_count += 1
                        rospy.loginfo('Follower: tiba di sekitar tujuan, merapatkan lokalisasi (%d/%d)',
                                      self.settle_count, self.settle_max)
                        self.rapatkan()
                        try:
                            rx, ry, ryaw = self.robot_pose()
                        except tf2_ros.TransformException:
                            pass
                        sisa = math.hypot(self.path_xy[-1][0] - rx, self.path_xy[-1][1] - ry)
                        if sisa >= self.p['xy_tol']:
                            rospy.loginfo('Follower: sisa jarak %.3f m, koreksi posisi pelan', sisa)
                            rate.sleep()
                            continue
                    sisa = math.hypot(self.path_xy[-1][0] - rx, self.path_xy[-1][1] - ry)
                    self.active = False
                    self.stop()
                    rospy.loginfo('Follower: goal tercapai (sisa %.3f m)', sisa)
                else:
                    d = self.path_clearance(rx, ry, ryaw)
                    if d < self.stop_dist:
                        rospy.logwarn_throttle(1.0, 'Follower: rintangan di jalur (celah %.2f m), '
                                               'berhenti, menunggu jalur baru', d)
                        self.stop()
                    else:
                        # melambat bertahap saat ada rintangan dekat jalur
                        k = 1.0
                        slow = self.robot_radius + self.slow_margin
                        if d < slow:
                            k = max(0.5, (d - self.stop_dist) / (slow - self.stop_dist))
                        if self.settle_count > 0:
                            v_ = math.hypot(vx, vy)
                            if v_ > self.settle_vel:
                                k = min(k, self.settle_vel / v_)
                        cmd = Twist()
                        cmd.linear.x = vx * k
                        cmd.linear.y = vy * k
                        cmd.angular.z = wz
                        self.cmd_pub.publish(cmd)
            rate.sleep()


if __name__ == '__main__':
    rospy.init_node('astar_path_follower')
    AStarPathFollower().spin()
