#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
pose_awal.py - Mempercepat lokalisasi AMCL di ruang uji (ROS Melodic, Python 2/3)

  rosrun nexus_navigation pose_awal.py simpan   -> simpan posisi robot SEKARANG
                                                   (setelah lokalisasi bagus) sebagai
                                                   posisi start tetap
  rosrun nexus_navigation pose_awal.py pasang   -> kirim posisi start tersimpan ke AMCL
                                                   + paksa AMCL konvergen tanpa robot bergerak
  rosrun nexus_navigation pose_awal.py rapat    -> hanya paksa AMCL konvergen
                                                   (dipakai setelah 2D Pose Estimate manual)
"""
from __future__ import print_function

import math
import os
import sys

import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_srvs.srv import Empty
from tf.transformations import euler_from_quaternion, quaternion_from_euler

YAML = os.path.expanduser('~/astar/src/nexus/nexus_navigation/config/start_pose.yaml')


def rapat(n=40):
    rospy.wait_for_service('/request_nomotion_update', timeout=10)
    srv = rospy.ServiceProxy('/request_nomotion_update', Empty)
    print('Memaksa AMCL konvergen (%d update, robot diam)...' % n)
    for _ in range(n):
        srv()
        rospy.sleep(0.15)
    msg = rospy.wait_for_message('/amcl_pose', PoseWithCovarianceStamped, timeout=5)
    cov = msg.pose.covariance
    print('Selesai. Ketidakpastian: x=%.3f m, y=%.3f m, yaw=%.1f deg'
          % (math.sqrt(cov[0]), math.sqrt(cov[7]), math.degrees(math.sqrt(cov[35]))))
    print('(< 0.05 m dan < 3 deg = lokalisasi bagus)')


def simpan():
    msg = rospy.wait_for_message('/amcl_pose', PoseWithCovarianceStamped, timeout=5)
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
    with open(YAML, 'w') as f:
        f.write('# Posisi start tetap di ruang uji (dibuat oleh pose_awal.py simpan)\n')
        f.write('initial_pose_x: %.3f\ninitial_pose_y: %.3f\ninitial_pose_a: %.3f\n'
                % (p.x, p.y, yaw))
        f.write('initial_cov_xx: 0.04\ninitial_cov_yy: 0.04\ninitial_cov_aa: 0.03\n')
    print('Tersimpan ke %s: x=%.3f y=%.3f yaw=%.1f deg' % (YAML, p.x, p.y, math.degrees(yaw)))
    print('Tandai posisi & arah robot ini di lantai (lakban) sebagai TITIK START.')


def pasang():
    vals = {}
    for line in open(YAML):
        if ':' in line and not line.strip().startswith('#'):
            k, v = line.split(':', 1)
            vals[k.strip()] = float(v)
    pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1, latch=True)
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.header.stamp = rospy.Time.now()
    m.pose.pose.position.x = vals['initial_pose_x']
    m.pose.pose.position.y = vals['initial_pose_y']
    q = quaternion_from_euler(0, 0, vals['initial_pose_a'])
    m.pose.pose.orientation.x, m.pose.pose.orientation.y = q[0], q[1]
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = q[2], q[3]
    m.pose.covariance[0] = vals.get('initial_cov_xx', 0.04)
    m.pose.covariance[7] = vals.get('initial_cov_yy', 0.04)
    m.pose.covariance[35] = vals.get('initial_cov_aa', 0.03)
    rospy.sleep(0.5)
    pub.publish(m)
    print('Posisi start dikirim ke AMCL: x=%.3f y=%.3f yaw=%.1f deg'
          % (vals['initial_pose_x'], vals['initial_pose_y'], math.degrees(vals['initial_pose_a'])))
    rospy.sleep(1.0)
    rapat()


if __name__ == '__main__':
    mode = sys.argv[1] if len(sys.argv) > 1 else 'rapat'
    rospy.init_node('pose_awal', anonymous=True)
    {'simpan': simpan, 'pasang': pasang, 'rapat': rapat}.get(mode, rapat)()
