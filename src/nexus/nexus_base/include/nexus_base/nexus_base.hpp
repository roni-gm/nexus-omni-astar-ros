#ifndef NEXUS_BASE_HPP
#define NEXUS_BASE_HPP

#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <tf/tf.h>
#include <tf/transform_broadcaster.h>

#include <nexus_base/motor_speed_controller.hpp>
#include <nexus_kinematics/nexus_kinematics.hpp>

#include "nexus_msgs/Encoder.h"
#include "nexus_msgs/WheelCommand.h"
#include "ros/ros.h"

class NexusBase {
  using Encoder = nexus_msgs::Encoder;
  using WheelCommand = nexus_msgs::WheelCommand;
  using Twist = geometry_msgs::Twist;
  using Odometry = nav_msgs::Odometry;

 public:
  NexusBase();

 private:
  void encoderCb(const Encoder::ConstPtr& msg);
  void cmdVelCb(const Twist::ConstPtr& msg);

  void handleOdomTf(const nexus_kinematics::BodyVelocity& bodyvel,
                    const ros::Time now, const double dt);
  void handleCmdTimerCb(const ros::TimerEvent& event);

 private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Publisher odom_pub_;
  ros::Publisher wheel_command_pub_;
  ros::Subscriber encoder_sub_;
  ros::Subscriber cmd_vel_sub_;
  nexus_kinematics::NexusKinematics* nexus_kinematics_;
  Odometry odometry_;
  tf::TransformBroadcaster odom_broadcaster_;
  ros::Timer cmd_vel_timer_;
  ros::Time last_encoder_time_;
  ros::Time last_time_cmd_vel_;
  Twist twist_cmd_;
  std::string base_frame_;
  std::string odom_frame_;
  double wheel_radius_;
  double wheel_base_;
  int ppr_;
  bool open_loop_;

  double x_{0.0}, y_{0.0}, th_{0.0};

  std::shared_ptr<MotorSpeedController> fl_controller_;
  std::shared_ptr<MotorSpeedController> fr_controller_;
  std::shared_ptr<MotorSpeedController> rl_controller_;
  std::shared_ptr<MotorSpeedController> rr_controller_;
};

#endif
