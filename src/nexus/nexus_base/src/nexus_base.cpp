#include <nexus_base/nexus_base.hpp>

NexusBase::NexusBase()
    : pnh_("~"),
      last_encoder_time_(ros::Time::now())
{

  pnh_.param<std::string>("base_frame", base_frame_, "base_footprint");
  ROS_INFO_STREAM("base_frame: " << base_frame_);
  pnh_.param<std::string>("odom_frame", odom_frame_, "odom");
  ROS_INFO_STREAM("odom_frame: " << odom_frame_);
  pnh_.param("ppr", ppr_, 1024);
  ROS_INFO_STREAM("ppr: " << ppr_);
  pnh_.param("wheel_radius", wheel_radius_, 0.05);
  ROS_INFO_STREAM("wheel_radius: " << wheel_radius_);
  pnh_.param("wheel_base", wheel_base_, 0.17);
  ROS_INFO_STREAM("wheel_base: " << wheel_base_);
  pnh_.param("open_loop", open_loop_, false);
  ROS_INFO_STREAM("open_loop: " << open_loop_);

  float kp;
  float ki;
  float kd;
  float kv;
  float output_min;
  float output_max;
  float tolerance;
  float min_pwm;
  float derivative_alpha;

  pnh_.param<float>("fl/kp", kp, 0.0);
  pnh_.param<float>("fl/ki", ki, 0.0);
  pnh_.param<float>("fl/kd", kd, 0.0);
  pnh_.param<float>("fl/kv", kv, 0.0);
  pnh_.param<float>("fl/output_min", output_min, 0.0);
  pnh_.param<float>("fl/output_max", output_max, 0.0);
  pnh_.param<float>("fl/tolerance", tolerance, 0.1);
  pnh_.param<float>("fl/min_pwm", min_pwm, 0.0);
  pnh_.param<float>("fl/derivative_alpha", derivative_alpha, 0.0);

  fl_controller_ = std::make_shared<MotorSpeedController>(kp,
                                                          ki,
                                                          kd,
                                                          kv,
                                                          output_min,
                                                          output_max,
                                                          tolerance,
                                                          min_pwm,
                                                          derivative_alpha);

  pnh_.param<float>("fr/kp", kp, 0.0);
  pnh_.param<float>("fr/ki", ki, 0.0);
  pnh_.param<float>("fr/kd", kd, 0.0);
  pnh_.param<float>("fr/kv", kv, 0.0);
  pnh_.param<float>("fr/output_min", output_min, 0.0);
  pnh_.param<float>("fr/output_max", output_max, 0.0);
  pnh_.param<float>("fr/tolerance", tolerance, 0.1);
  pnh_.param<float>("fr/min_pwm", min_pwm, 0.0);
  pnh_.param<float>("fr/derivative_alpha", derivative_alpha, 0.0);

  fr_controller_ = std::make_shared<MotorSpeedController>(kp,
                                                          ki,
                                                          kd,
                                                          kv,
                                                          output_min,
                                                          output_max,
                                                          tolerance,
                                                          min_pwm,
                                                          derivative_alpha);

  pnh_.param<float>("rl/kp", kp, 0.0);
  pnh_.param<float>("rl/ki", ki, 0.0);
  pnh_.param<float>("rl/kd", kd, 0.0);
  pnh_.param<float>("rl/kv", kv, 0.0);
  pnh_.param<float>("rl/output_min", output_min, 0.0);
  pnh_.param<float>("rl/output_max", output_max, 0.0);
  pnh_.param<float>("rl/tolerance", tolerance, 0.1);
  pnh_.param<float>("rl/min_pwm", min_pwm, 0.0);
  pnh_.param<float>("rl/derivative_alpha", derivative_alpha, 0.0);

  rl_controller_ = std::make_shared<MotorSpeedController>(kp,
                                                          ki,
                                                          kd,
                                                          kv,
                                                          output_min,
                                                          output_max,
                                                          tolerance,
                                                          min_pwm,
                                                          derivative_alpha);

  pnh_.param<float>("rr/kp", kp, 0.0);
  pnh_.param<float>("rr/ki", ki, 0.0);
  pnh_.param<float>("rr/kd", kd, 0.0);
  pnh_.param<float>("rr/kv", kv, 0.0);
  pnh_.param<float>("rr/output_min", output_min, 0.0);
  pnh_.param<float>("rr/output_max", output_max, 0.0);
  pnh_.param<float>("rr/tolerance", tolerance, 0.1);
  pnh_.param<float>("rr/min_pwm", min_pwm, 0.0);
  pnh_.param<float>("rr/derivative_alpha", derivative_alpha, 0.0);

  rr_controller_ = std::make_shared<MotorSpeedController>(kp,
                                                          ki,
                                                          kd,
                                                          kv,
                                                          output_min,
                                                          output_max,
                                                          tolerance,
                                                          min_pwm,
                                                          derivative_alpha);

  nexus_kinematics_ = new nexus_kinematics::NexusKinematics(wheel_radius_, wheel_base_, ppr_);

  odom_pub_ = nh_.advertise<Odometry>("odom", 1);
  wheel_command_pub_ = nh_.advertise<WheelCommand>("wheel_command", 1);

  encoder_sub_ = nh_.subscribe("encoder", 1, &NexusBase::encoderCb, this);
  cmd_vel_sub_ = nh_.subscribe("cmd_vel", 1, &NexusBase::cmdVelCb, this);

  cmd_vel_timer_ = nh_.createTimer(ros::Duration(1.0 / 33.0), &NexusBase::handleCmdTimerCb, this);
  cmd_vel_timer_.start();
}

void NexusBase::encoderCb(const Encoder::ConstPtr &msg)
{
  std::array<int64_t, nexus_kinematics::WHEEL_COUNT> encoder;
  encoder[nexus_kinematics::FRONT_LEFT] = msg->wheel_front_left;
  encoder[nexus_kinematics::FRONT_RIGHT] = msg->wheel_front_right;
  encoder[nexus_kinematics::REAR_LEFT] = msg->wheel_rear_left;
  encoder[nexus_kinematics::REAR_RIGHT] = msg->wheel_rear_right;
  ros::Time now = ros::Time::now();
  double dt = (now - last_encoder_time_).toSec();
  last_encoder_time_ = now;
  nexus_kinematics_->updateEncoders(encoder, dt);
  nexus_kinematics::BodyVelocity bodyvel = nexus_kinematics_->forwardKinematics();

  // std::cout << std::fixed << std::setprecision(4)
  //           << "  FL=" << nexus_kinematics_->wheel(nexus_kinematics::FRONT_LEFT).rpm()
  //           << "  FR=" << nexus_kinematics_->wheel(nexus_kinematics::FRONT_RIGHT).rpm()
  //           << "  RL=" << nexus_kinematics_->wheel(nexus_kinematics::REAR_LEFT).rpm()
  //           << "  RR=" << nexus_kinematics_->wheel(nexus_kinematics::REAR_RIGHT).rpm()
  //           << '\n';
  handleOdomTf(bodyvel, now, dt);
}

void NexusBase::handleOdomTf(const nexus_kinematics::BodyVelocity &bodyvel, const ros::Time now, const double dt)
{

  // std::cout << bodyvel.vx << "  " << bodyvel.vy << "  " << bodyvel.wz << "\n";
  // std::cout << dt << "\n";

  double dx = bodyvel.vx * dt;
  double dy = bodyvel.vy * dt;
  double dheading = bodyvel.wz * dt;

  if (std::fabs(dheading) < 1e-6)
  {
    // For very small dheading, approximate to linear motion
    x_ = x_ + ((dx * std::cos(th_)) - (dy * std::sin(th_)));
    y_ = y_ + ((dx * std::sin(th_)) + (dy * std::cos(th_)));
    th_ = th_ + dheading;
  }
  else
  {
    const double heading_old = th_;
    th_ = th_ + dheading;
    x_ = x_ + ((dx / dheading) * (std::sin(th_) - std::sin(heading_old))) +
         ((dy / dheading) * (std::cos(th_) - std::cos(heading_old)));
    y_ = y_ - (dx / dheading) * (std::cos(th_) - std::cos(heading_old)) +
         (dy / dheading) * (std::sin(th_) - std::sin(heading_old));
  }

  // std::cout << d_x << "  " << d_y << "  " << d_th << "   " << dt << "\n";
  // std::cout << x_ << "  " << y_ << "  " << th_ << "\n";

  geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(th_);

  geometry_msgs::TransformStamped odom_trans;
  odom_trans.header.stamp = ros::Time::now();
  odom_trans.header.frame_id = odom_frame_;
  odom_trans.child_frame_id = base_frame_;

  odom_trans.transform.translation.x = x_;
  odom_trans.transform.translation.y = y_;
  odom_trans.transform.translation.z = 0.0;
  odom_trans.transform.rotation = odom_quat;

  odom_broadcaster_.sendTransform(odom_trans);
  nav_msgs::Odometry odom;
  odom.header.stamp = ros::Time::now();
  odom.header.frame_id = odom_frame_;

  odom.pose.pose.position.x = x_;
  odom.pose.pose.position.y = y_;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation = odom_quat;

  odom.child_frame_id = base_frame_;
  odom.twist.twist.linear.x = bodyvel.vx;
  odom.twist.twist.linear.y = bodyvel.vy;
  odom.twist.twist.angular.z = bodyvel.wz;

  odom_pub_.publish(odom);
}

void NexusBase::cmdVelCb(const Twist::ConstPtr &msg)
{
  twist_cmd_ = *msg;
  last_time_cmd_vel_ = ros::Time::now();
}

void NexusBase::handleCmdTimerCb(const ros::TimerEvent &e)
{
  ros::Time now = ros::Time::now();
  double dt = (now - last_time_cmd_vel_).toSec();
  if (dt > 1.0)
  {
    twist_cmd_ = Twist();
  }
  nexus_kinematics::WheelSpeeds target_wheel_speed = nexus_kinematics_->inverseKinematics({twist_cmd_.linear.x, twist_cmd_.linear.y, twist_cmd_.angular.z});
  if (open_loop_)
  {
    nexus_kinematics::BodyVelocity cmd{twist_cmd_.linear.x, twist_cmd_.linear.y, twist_cmd_.angular.z};
    handleOdomTf(cmd, now, 1.0 / 33.0);
  }

  nexus_kinematics::WheelSpeeds current_wheel_speed = nexus_kinematics_->currentWheelSpeeds();

  // ROS_INFO_STREAM(
  //     "fl: " << target_wheel_speed.fl() << "   fr: " << target_wheel_speed.fr() << "   rl: " << target_wheel_speed.rl() << "   rr: " << target_wheel_speed.rr());
  // ROS_INFO_STREAM(
  //     "fl: " << current_wheel_speed.fl() << "   fr: " << current_wheel_speed.fr() << "   rl: " << current_wheel_speed.rl() << "   rr: " << current_wheel_speed.rr());
  // ROS_INFO_STREAM(
  //     "efl: " << target_wheel_speed.fl() - current_wheel_speed.fl() << "   efr: " << target_wheel_speed.fr() - current_wheel_speed.fr() << "   erl: " << target_wheel_speed.rl() - current_wheel_speed.rl() << "   err: " << target_wheel_speed.rr() - current_wheel_speed.rr());

  float fl_pwm = fl_controller_->update(target_wheel_speed.fl(), current_wheel_speed.fl(), dt);
  float fr_pwm = fr_controller_->update(target_wheel_speed.fr(), current_wheel_speed.fr(), dt);
  float rl_pwm = rl_controller_->update(target_wheel_speed.rl(), current_wheel_speed.rl(), dt);
  float rr_pwm = rr_controller_->update(target_wheel_speed.rr(), current_wheel_speed.rr(), dt);
  // ROS_INFO_STREAM(
  //     "fl_pwm: " << fl_pwm << "   fr_pwm: " << fr_pwm << "   rl_pwm: " << rl_pwm << "   rr_pwm: " << rr_pwm);
  WheelCommand wc;
  wc.wheel_front_left = fl_pwm;
  wc.wheel_front_right = fr_pwm;
  wc.wheel_rear_left = rl_pwm;
  wc.wheel_rear_right = rr_pwm;
  wheel_command_pub_.publish(wc);
}
