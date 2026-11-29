#!/usr/bin/env python3

import rospy
import zmq
import json
import threading
from nexus_msgs.msg import Encoder, WheelCommand

class NexusWebotsDriver:
  def __init__(self):
    rospy.init_node('nexus_webots_driver')
    self.context = zmq.Context()
    self.cmd_socket = self.context.socket(zmq.PUB)
    self.cmd_socket.bind("tcp://*:5555")
    self.encoder_socket = self.context.socket(zmq.SUB)
    self.encoder_socket.connect("tcp://localhost:5556")
    self.encoder_socket.setsockopt(zmq.SUBSCRIBE, b"")
    self.rate = rospy.Rate(30)  # 30 Hz



    self.cmd_sub = rospy.Subscriber('wheel_command', WheelCommand, self.wheel_command_callback)

    self.encoder_pub = rospy.Publisher('encoder', Encoder, queue_size=10)

    self.thread = threading.Thread(target=self.loop)
    self.thread.start()

  def wheel_command_callback(self, msg: WheelCommand):
    # Convert ROS Twist message to a dictionary
    cmd = {
      'fl': msg.wheel_front_left,
      'fr': msg.wheel_front_right,
      'bl': msg.wheel_rear_left,
      'br': msg.wheel_rear_right
    }
    # Publish the command as a JSON string
    self.cmd_socket.send_string(json.dumps(cmd))

  def loop(self):
    while not rospy.is_shutdown():
      try:
        encoder_msg = self.encoder_socket.recv_string(flags=zmq.NOBLOCK)
        data = json.loads(encoder_msg)
        # rospy.loginfo(f"Received encoder data: {data}")
        encoder = Encoder()
        encoder.wheel_front_left = int(data['fl'])
        encoder.wheel_front_right = int(data['fr'])
        encoder.wheel_rear_left = int(data['bl'])
        encoder.wheel_rear_right = int(data['br'])
        self.encoder_pub.publish(encoder)
      except zmq.Again:
        pass
      self.rate.sleep()

if __name__ == '__main__':
  driver = NexusWebotsDriver()
  rospy.spin()
