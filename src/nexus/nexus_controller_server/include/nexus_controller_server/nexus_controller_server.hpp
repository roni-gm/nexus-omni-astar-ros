#pragma once
#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/Twist.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/utils.h>

class NexusControllerServer
{
public:
  NexusControllerServer();

private:
  double getYaw(const geometry_msgs::Quaternion &q)
  {
    tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);
    return tf2::getYaw(tf_q);
  }

private:
  void pathCallback(const nav_msgs::Path::ConstPtr &msg);
  void controlLoop(const ros::TimerEvent &event);
  void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg);
  bool isFree(double wx, double wy);
  bool checkLine(double x1, double y1, double x2, double y2);
  nav_msgs::Path smoothPath(const nav_msgs::Path &raw_path);
  nav_msgs::Path splineSmooth(const nav_msgs::Path &raw_path);
  geometry_msgs::PoseStamped catmullRom(const geometry_msgs::PoseStamped &p0,
                                        const geometry_msgs::PoseStamped &p1,
                                        const geometry_msgs::PoseStamped &p2,
                                        const geometry_msgs::PoseStamped &p3,
                                        double t);

private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Publisher cmd_pub_;
  ros::Publisher smooth_path_pub_;
  ros::Subscriber path_sub_;
  ros::Subscriber map_sub_;
  nav_msgs::OccupancyGrid map_;
  bool map_received_;
  ros::Timer timer_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  nav_msgs::Path current_path_;
  int target_index_;

  std::string map_frame_;
  std::string base_frame_;
  int samples_;
  double inflation_radius_;
  double max_shortcut_distance_;
  double kp_;
  double kp_yaw_;
  double tolerance_;
};
