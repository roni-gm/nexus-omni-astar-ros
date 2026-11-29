#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <nexus_msgs/OdomLite.h>
#include <ros/ros.h>
#include <tf2_ros/transform_broadcaster.h>

namespace {

constexpr double kUnused = 1e6;  // "no information" for z, roll, pitch

std::array<double, 36> makeCov(double var_x, double var_y, double var_yaw)
{
  std::array<double, 36> c{};  // zero-initialized
  c[0] = var_x;     // x
  c[7] = var_y;     // y
  c[14] = kUnused;  // z
  c[21] = kUnused;  // roll
  c[28] = kUnused;  // pitch
  c[35] = var_yaw;  // yaw
  return c;
}

std::vector<double> getVar(ros::NodeHandle &pnh, const std::string &name,
                           const std::vector<double> &fallback)
{
  std::vector<double> v;
  if (pnh.getParam(name, v) && v.size() == 3) return v;
  return fallback;
}

}  // namespace

class OdomNode
{
public:
  OdomNode(ros::NodeHandle &nh, ros::NodeHandle &pnh)
  {
    pnh.param<std::string>("odom_frame", odom_frame_, "odom");
    pnh.param<std::string>("base_frame", base_frame_, "base_link");
    pnh.param("publish_tf", publish_tf_, true);

    const auto pv = getVar(pnh, "pose_var", {0.01, 0.01, 0.02});
    const auto tv = getVar(pnh, "twist_var", {0.005, 0.005, 0.01});
    pose_cov_ = makeCov(pv[0], pv[1], pv[2]);
    twist_cov_ = makeCov(tv[0], tv[1], tv[2]);

    pub_ = nh.advertise<nav_msgs::Odometry>("odom", 10);
    sub_ = nh.subscribe("odom_lite", 10, &OdomNode::callback, this);
  }

private:
  void callback(const nexus_msgs::OdomLite::ConstPtr &m)
  {
    const double values[] = {m->x, m->y, m->theta, m->vx, m->vy, m->wz};
    for (double v : values) {
      if (!std::isfinite(v)) {
        ROS_WARN_THROTTLE(1.0, "odom_lite contains NaN/inf, message dropped");
        return;
      }
    }

    const ros::Time now = ros::Time::now();
    const double qz = std::sin(0.5 * m->theta);  // planar yaw -> quaternion
    const double qw = std::cos(0.5 * m->theta);

    nav_msgs::Odometry odom;
    odom.header.stamp = now;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = m->x;
    odom.pose.pose.position.y = m->y;
    odom.pose.pose.orientation.z = qz;
    odom.pose.pose.orientation.w = qw;
    std::copy(pose_cov_.begin(), pose_cov_.end(), odom.pose.covariance.begin());
    odom.twist.twist.linear.x = m->vx;  // already in the body frame
    odom.twist.twist.linear.y = m->vy;
    odom.twist.twist.angular.z = m->wz;
    std::copy(twist_cov_.begin(), twist_cov_.end(), odom.twist.covariance.begin());
    pub_.publish(odom);

    if (publish_tf_) {
      geometry_msgs::TransformStamped t;
      t.header.stamp = now;
      t.header.frame_id = odom_frame_;
      t.child_frame_id = base_frame_;
      t.transform.translation.x = m->x;
      t.transform.translation.y = m->y;
      t.transform.rotation.z = qz;
      t.transform.rotation.w = qw;
      tf_br_.sendTransform(t);
    }
  }

  std::string odom_frame_, base_frame_;
  bool publish_tf_ = true;
  std::array<double, 36> pose_cov_, twist_cov_;

  ros::Publisher pub_;
  ros::Subscriber sub_;
  tf2_ros::TransformBroadcaster tf_br_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "odom_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  OdomNode node(nh, pnh);
  ros::spin();
  return 0;
}