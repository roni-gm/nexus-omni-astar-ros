#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
scan_map_check.py - Cek seberapa "menempel" scan LiDAR pada dinding peta (ROS1, Python 2/3)

Setiap titik /scan ditransformasi ke frame map memakai TF (hasil AMCL), lalu
dicek apakah ada sel occupied peta dalam radius ~tolerance. Persentase titik
yang cocok dicetak tiap detik:
    > 80 %  : lokalisasi baik
    50-80 % : meragukan (cek pose awal / odometri / peta)
    < 50 %  : lokalisasi salah (cek lidar_yaw, offset LiDAR, peta)

Pakai:
    rosrun nexus_navigation scan_map_check.py
    rosrun nexus_navigation scan_map_check.py _tolerance:=0.10 _max_range:=6.0
"""
from __future__ import print_function, division

import math

import numpy as np
import rospy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf.transformations import euler_from_quaternion


class ScanMapCheck(object):

    def __init__(self):
        self.tol = rospy.get_param('~tolerance', 0.10)        # meter
        self.max_range = rospy.get_param('~max_range', 8.0)   # meter
        self.map_frame = rospy.get_param('~map_frame', 'map')
        self.period = rospy.get_param('~period', 1.0)         # detik

        self.mask = None
        self.info = None
        self.last_print = rospy.Time(0)
        self.history = []

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        rospy.Subscriber('/map', OccupancyGrid, self.cb_map, queue_size=1)
        rospy.Subscriber('/scan', LaserScan, self.cb_scan, queue_size=1)
        rospy.loginfo('scan_map_check: menunggu /map dan /scan ...')

    def cb_map(self, msg):
        w, h = msg.info.width, msg.info.height
        occ = np.array(msg.data, dtype=np.int16).reshape(h, w) >= 65
        # Dilasi sederhana sel occupied sebesar tolerance (tanpa scipy)
        r = int(math.ceil(self.tol / msg.info.resolution))
        mask = np.zeros_like(occ)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy > r * r:
                    continue
                shifted = np.zeros_like(occ)
                ys = slice(max(0, dy), h + min(0, dy))
                yd = slice(max(0, -dy), h + min(0, -dy))
                xs = slice(max(0, dx), w + min(0, dx))
                xd = slice(max(0, -dx), w + min(0, -dx))
                shifted[ys, xs] = occ[yd, xd]
                mask |= shifted
        self.mask = mask
        self.info = msg.info
        rospy.loginfo('scan_map_check: peta %dx%d diterima (res %.3f m)',
                      w, h, msg.info.resolution)

    def cb_scan(self, scan):
        if self.mask is None:
            return
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, scan.header.frame_id,
                                                scan.header.stamp, rospy.Duration(0.3))
        except tf2_ros.TransformException as e:
            rospy.logwarn_throttle(2.0, 'scan_map_check: TF gagal: %s', e)
            return

        tr = t.transform.translation
        q = t.transform.rotation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

        r = np.array(scan.ranges, dtype=np.float64)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        ok = np.isfinite(r) & (r >= max(scan.range_min, 0.05)) & \
            (r <= min(scan.range_max, self.max_range))
        if ok.sum() < 10:
            return
        r, a = r[ok], a[ok]

        px = tr.x + r * np.cos(a + yaw)
        py = tr.y + r * np.sin(a + yaw)

        info = self.info
        mx = np.floor((px - info.origin.position.x) / info.resolution).astype(int)
        my = np.floor((py - info.origin.position.y) / info.resolution).astype(int)
        inside = (mx >= 0) & (my >= 0) & (mx < info.width) & (my < info.height)

        hit = np.zeros(len(px), dtype=bool)
        hit[inside] = self.mask[my[inside], mx[inside]]
        ratio = 100.0 * hit.sum() / len(px)
        self.history.append(ratio)

        now = rospy.Time.now()
        if (now - self.last_print).to_sec() >= self.period:
            self.last_print = now
            avg = sum(self.history) / len(self.history)
            self.history = []
            if avg > 80:
                status = 'BAIK'
            elif avg > 50:
                status = 'MERAGUKAN'
            else:
                status = 'SALAH'
            rospy.loginfo('scan cocok dengan dinding peta: %5.1f %%  [%s]  '
                          'pose LiDAR di map: x=%.2f y=%.2f yaw=%.1f deg',
                          avg, status, tr.x, tr.y, math.degrees(yaw))


if __name__ == '__main__':
    rospy.init_node('scan_map_check')
    ScanMapCheck()
    rospy.spin()
