#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
astar_data_logger.py  -  Pengambil data pengujian A* (ROS Melodic, Python 2/3)
 1. (opsional) catat posisi rintangan dengan tool "Publish Point" di RViz
 2. set planner ke mode A* standar (w = 1.0, LOS pruning off)
 3. panggil /move_base/make_plan N kali dengan start & goal yang SAMA
 4. hitung metrik per run, rata-rata & simpangan baku, simpan ke CSV
"""
from __future__ import print_function

import csv
import math
import os
import sys
import time

import numpy as np
import rospy
import tf2_ros
import dynamic_reconfigure.client
from geometry_msgs.msg import PointStamped, PoseStamped
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid, Path
from nav_msgs.srv import GetPlan
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion, quaternion_from_euler
from visualization_msgs.msg import Marker

try:
    input = raw_input  # Python 2
except NameError:
    pass

PLANNER_NS = '/move_base/AStarGlobalPlanner'
LETHAL = 100  # costmap 254 (lethal) dipublish sebagai 100 di OccupancyGrid


class AStarDataLogger(object):

    def __init__(self):
        self.scenario = rospy.get_param('~scenario', 'skenario1')
        self.mode = rospy.get_param('~mode', 'standar')        # standar / modifikasi
        self.runs = int(rospy.get_param('~runs', 5))
        self.w_mod = float(rospy.get_param('~w_modifikasi', 1.5))
        self.robot_radius = float(rospy.get_param('~robot_radius', 0.20))
        self.turn_thresh = math.radians(float(rospy.get_param('~turn_threshold_deg', 10.0)))
        self.sample_step = float(rospy.get_param('~sample_step', 0.025))
        self.search_radius = float(rospy.get_param('~search_radius', 3.0))
        self.out_dir = os.path.expanduser(rospy.get_param('~out_dir', '~/astar_data'))
        self.start_param = rospy.get_param('~start', None)     # [x, y, yaw_deg]
        self.goal_param = rospy.get_param('~goal', None)       # [x, y, yaw_deg]
        self.global_frame = rospy.get_param('~global_frame', 'map')
        self.base_frame = rospy.get_param('~base_frame', 'base_footprint')

        if not os.path.isdir(self.out_dir):
            os.makedirs(self.out_dir)

        self.grid = None
        self.grid_info = None
        self.last_stats = None
        self.stats_count = 0
        self.obstacles = []
        self.collect_obstacles = False

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        rospy.Subscriber('/move_base/global_costmap/costmap', OccupancyGrid, self.cb_costmap)
        rospy.Subscriber('/move_base/global_costmap/costmap_updates', OccupancyGridUpdate,
                         self.cb_costmap_update)
        rospy.Subscriber(PLANNER_NS + '/astar_stats', String, self.cb_stats)
        rospy.Subscriber(PLANNER_NS + '/astar_expanded_nodes', Marker, self.cb_explored)
        rospy.Subscriber('/clicked_point', PointStamped, self.cb_clicked)

        self.pub_path = rospy.Publisher('/astar_path', Path, queue_size=1, latch=True)
        self.pub_explored = rospy.Publisher('/astar_explored', Marker, queue_size=1, latch=True)

    # ---------------- callbacks ----------------
    def cb_costmap(self, msg):
        self.grid_info = msg.info
        self.grid = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)

    def cb_costmap_update(self, msg):
        if self.grid is None:
            return
        patch = np.array(msg.data, dtype=np.int16).reshape(msg.height, msg.width)
        self.grid[msg.y:msg.y + msg.height, msg.x:msg.x + msg.width] = patch

    def cb_stats(self, msg):
        stats = {}
        for item in msg.data.split(','):
            if ':' in item:
                k, v = item.split(':', 1)
                stats[k.strip()] = v.strip()
        self.last_stats = stats
        self.stats_count += 1

    def cb_explored(self, msg):
        self.pub_explored.publish(msg)

    def cb_clicked(self, msg):
        if not self.collect_obstacles:
            return
        self.obstacles.append((msg.point.x, msg.point.y))
        print('  Rintangan %d: x = %.3f m, y = %.3f m'
              % (len(self.obstacles), msg.point.x, msg.point.y))

    # ---------------- helper ----------------
    def make_pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = self.global_frame
        p.header.stamp = rospy.Time.now()
        p.pose.position.x = x
        p.pose.position.y = y
        q = quaternion_from_euler(0.0, 0.0, yaw)
        p.pose.orientation.x, p.pose.orientation.y = q[0], q[1]
        p.pose.orientation.z, p.pose.orientation.w = q[2], q[3]
        return p

    def robot_pose(self):
        t = self.tf_buffer.lookup_transform(self.global_frame, self.base_frame,
                                            rospy.Time(0), rospy.Duration(3.0))
        tr, rot = t.transform.translation, t.transform.rotation
        yaw = euler_from_quaternion([rot.x, rot.y, rot.z, rot.w])[2]
        return tr.x, tr.y, yaw

    def set_planner_mode(self):
        client = dynamic_reconfigure.client.Client(PLANNER_NS, timeout=10)
        if self.mode == 'standar':
            cfg = {'heuristic_weight': 1.0, 'smooth_path': False, 'use_spline': False}
        else:
            cfg = {'heuristic_weight': self.w_mod, 'smooth_path': True, 'use_spline': False}
        result = client.update_configuration(cfg)
        print('Mode planner: %s  (heuristic_weight = %.2f, smooth_path = %s)'
              % (self.mode, result['heuristic_weight'], result['smooth_path']))

    @staticmethod
    def path_xy(plan):
        return np.array([[p.pose.position.x, p.pose.position.y] for p in plan], dtype=float)

    @staticmethod
    def path_length(xy):
        if len(xy) < 2:
            return 0.0
        return float(np.sum(np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1]))))

    def turning_points(self, xy):
        """Jumlah titik belok: perubahan arah > turn_threshold_deg antar segmen."""
        seg = np.diff(xy, axis=0)
        seg = seg[np.hypot(seg[:, 0], seg[:, 1]) > 1e-6]
        if len(seg) < 2:
            return 0
        heading = np.arctan2(seg[:, 1], seg[:, 0])
        dtheta = np.diff(heading)
        dtheta = np.abs((dtheta + np.pi) % (2.0 * np.pi) - np.pi)
        return int(np.sum(dtheta > self.turn_thresh))

    def densify(self, xy):
        pts = [xy[0]]
        for a, b in zip(xy[:-1], xy[1:]):
            d = math.hypot(b[0] - a[0], b[1] - a[1])
            n = max(1, int(math.ceil(d / self.sample_step)))
            for k in range(1, n + 1):
                pts.append(a + (b - a) * (float(k) / n))
        return np.array(pts)

    def min_obstacle_distance(self, xy):
        """Jarak minimum (m) dari titik lintasan ke sel lethal costmap global."""
        if self.grid is None:
            return float('nan')
        info = self.grid_info
        res = info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        h, w = self.grid.shape
        r = int(math.ceil(self.search_radius / res))
        best = float('inf')
        for x, y in self.densify(xy):
            cx = int((x - ox) / res)
            cy = int((y - oy) / res)
            x0, x1 = max(0, cx - r), min(w, cx + r + 1)
            y0, y1 = max(0, cy - r), min(h, cy + r + 1)
            if x0 >= x1 or y0 >= y1:
                continue
            iy, ix = np.nonzero(self.grid[y0:y1, x0:x1] == LETHAL)
            if len(ix) == 0:
                continue
            wx = ox + (ix + x0 + 0.5) * res
            wy = oy + (iy + y0 + 0.5) * res
            best = min(best, float(np.min(np.hypot(wx - x, wy - y))))
        return best if best != float('inf') else self.search_radius

    # ---------------- langkah pengujian ----------------
    def record_obstacles(self):
        print('\n[1] Catat rintangan: di RViz pilih "Publish Point", klik titik tengah tiap rintangan.')
        print('    Tekan ENTER kalau sudah selesai (ENTER langsung = lewati).')
        self.collect_obstacles = True
        input()
        self.collect_obstacles = False
        path = os.path.join(self.out_dir, '%s_rintangan.csv' % self.scenario)
        with open(path, 'w') as f:
            wr = csv.writer(f)
            wr.writerow(['no', 'x_m', 'y_m'])
            for i, (x, y) in enumerate(self.obstacles, 1):
                wr.writerow([i, '%.3f' % x, '%.3f' % y])
        print('    %d rintangan disimpan ke %s' % (len(self.obstacles), path))

    def get_start_goal(self):
        if self.start_param:
            sx, sy, syaw = self.start_param[0], self.start_param[1], math.radians(self.start_param[2])
        else:
            sx, sy, syaw = self.robot_pose()
            print('    Start diambil dari posisi robot (AMCL).')
        if not self.goal_param:
            rospy.logfatal('Parameter ~goal belum diisi, contoh: _goal:="[2.0, 1.5, 0.0]"')
            sys.exit(1)
        gx, gy, gyaw = self.goal_param[0], self.goal_param[1], math.radians(self.goal_param[2])
        return (sx, sy, syaw), (gx, gy, gyaw)

    def run(self):
        print('Menunggu costmap global dan service /move_base/make_plan ...')
        rospy.wait_for_service('/move_base/make_plan')
        while self.grid is None and not rospy.is_shutdown():
            rospy.sleep(0.2)
        make_plan = rospy.ServiceProxy('/move_base/make_plan', GetPlan)

        self.record_obstacles()

        print('\n[2] Mengatur mode planner')
        self.set_planner_mode()
        rospy.sleep(0.5)

        (sx, sy, syaw), (gx, gy, gyaw) = self.get_start_goal()
        straight = math.hypot(gx - sx, gy - sy)
        print('    Start = (%.3f, %.3f) m, Goal = (%.3f, %.3f) m, jarak garis lurus = %.3f m'
              % (sx, sy, gx, gy, straight))

        print('\n[3] Menjalankan %d pengulangan ...' % self.runs)
        header = ['run', 'skenario', 'mode', 'heuristic_weight', 'los_pruning',
                  'start_x', 'start_y', 'goal_x', 'goal_y', 'jarak_garis_lurus_m',
                  'waktu_pencarian_ms', 'node_dieksplorasi', 'panjang_jalur_m',
                  'jumlah_waypoint', 'jumlah_titik_belok', 'jarak_min_rintangan_m',
                  'tabrakan']
        rows = []
        for i in range(1, self.runs + 1):
            if rospy.is_shutdown():
                break
            before = self.stats_count
            try:
                resp = make_plan(self.make_pose(sx, sy, syaw), self.make_pose(gx, gy, gyaw), 0.0)
            except rospy.ServiceException as e:
                print('  Run %d gagal: %s' % (i, e))
                continue
            t0 = time.time()
            while self.stats_count == before and time.time() - t0 < 3.0:
                rospy.sleep(0.05)
            plan = resp.plan.poses
            st = self.last_stats or {}
            if not plan or st.get('success') != 'true':
                print('  Run %d: jalur TIDAK ditemukan' % i)
                continue

            self.pub_path.publish(resp.plan)
            xy = self.path_xy(plan)
            dmin = self.min_obstacle_distance(xy)
            row = [i, self.scenario, self.mode, st.get('heuristic_weight', ''),
                   st.get('los_pruning', ''),
                   '%.3f' % sx, '%.3f' % sy, '%.3f' % gx, '%.3f' % gy, '%.3f' % straight,
                   '%.3f' % float(st.get('planning_time_ms', 'nan')),
                   int(st.get('expanded_nodes', 0)),
                   '%.3f' % self.path_length(xy),
                   len(plan),
                   self.turning_points(xy),
                   '%.3f' % dmin,
                   'Ya' if dmin < self.robot_radius else 'Tidak']
            rows.append(row)
            print('  Run %d: t=%s ms | node=%s | L=%s m | wp=%s | belok=%s | dmin=%s m | tabrakan=%s'
                  % (i, row[10], row[11], row[12], row[13], row[14], row[15], row[16]))
            rospy.sleep(1.0)

        if not rows:
            print('Tidak ada data yang berhasil diambil.')
            return
        self.save(header, rows)

    def save(self, header, rows):
        tag = '%s_%s' % (self.scenario, self.mode)
        path_runs = os.path.join(self.out_dir, '%s_runs.csv' % tag)
        with open(path_runs, 'w') as f:
            wr = csv.writer(f)
            wr.writerow(header)
            wr.writerows(rows)

        metrics = [('waktu_pencarian_ms', 10), ('node_dieksplorasi', 11),
                   ('panjang_jalur_m', 12), ('jumlah_waypoint', 13),
                   ('jumlah_titik_belok', 14), ('jarak_min_rintangan_m', 15)]
        path_sum = os.path.join(self.out_dir, '%s_ringkasan.csv' % tag)
        print('\n[4] Ringkasan %s (n = %d)' % (tag, len(rows)))
        with open(path_sum, 'w') as f:
            wr = csv.writer(f)
            wr.writerow(['metrik', 'rata_rata', 'simpangan_baku', 'n'])
            for name, col in metrics:
                vals = np.array([float(r[col]) for r in rows])
                mean = float(np.mean(vals))
                std = float(np.std(vals, ddof=1)) if len(vals) > 1 else 0.0
                wr.writerow([name, '%.3f' % mean, '%.3f' % std, len(vals)])
                print('    %-24s %10.3f +/- %.3f' % (name, mean, std))
            n_col = sum(1 for r in rows if r[16] == 'Ya')
            wr.writerow(['tabrakan', '%d dari %d' % (n_col, len(rows)), '', len(rows)])
            print('    %-24s %d dari %d run' % ('tabrakan', n_col, len(rows)))
        print('\nData per run : %s\nRingkasan    : %s' % (path_runs, path_sum))


if __name__ == '__main__':
    rospy.init_node('astar_data_logger')
    AStarDataLogger().run()
