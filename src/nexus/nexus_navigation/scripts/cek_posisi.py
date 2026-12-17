#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""cek_posisi.py - tampilkan posisi robot dari TF (peta), AMCL, dan odometry sekaligus."""
from __future__ import print_function
import math
import rospy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry


def yaw_deg(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def ambil(topik, tipe, tunggu):
    try:
        return rospy.wait_for_message(topik, tipe, timeout=tunggu)
    except rospy.ROSException:
        return None


rospy.init_node('cek_posisi', anonymous=True)
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf)
rospy.sleep(1.0)

print('=' * 60)
try:
    t = buf.lookup_transform('map', 'base_footprint', rospy.Time(0), rospy.Duration(3.0)).transform
    print('1. TF peta (map -> base_footprint)  [dipakai planner & follower]')
    print('   x=%.3f  y=%.3f  yaw=%.1f deg' % (t.translation.x, t.translation.y, yaw_deg(t.rotation)))
except Exception as e:
    print('1. TF peta: tidak tersedia (%s)' % e)

a = ambil('/amcl_pose', PoseWithCovarianceStamped, 2.0)
if a:
    p, q, c = a.pose.pose.position, a.pose.pose.orientation, a.pose.covariance
    print('2. AMCL (/amcl_pose)')
    print('   x=%.3f  y=%.3f  yaw=%.1f deg' % (p.x, p.y, yaw_deg(q)))
    print('   ketidakpastian: x=%.3f m  y=%.3f m  yaw=%.1f deg'
          % (math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.degrees(math.sqrt(max(c[35], 0)))))
else:
    print('2. AMCL: belum ada update baru (normal saat robot diam; jalankan cari_posisi.py dulu)')

o = ambil('/odom', Odometry, 2.0)
if o:
    p, q = o.pose.pose.position, o.pose.pose.orientation
    print('3. Odometry (/odom)  [dari encoder, dihitung sejak T1 dinyalakan]')
    print('   x=%.3f  y=%.3f  yaw=%.1f deg' % (p.x, p.y, yaw_deg(q)))
else:
    print('3. Odometry: /odom tidak ada data')
print('=' * 60)
