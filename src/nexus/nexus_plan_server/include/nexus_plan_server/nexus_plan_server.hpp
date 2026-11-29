#pragma once

#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/utils.h>

#include <vector>
#include <cmath>
#include <cstdlib>
#include <ctime>

struct Node
{
  double x, y, yaw;
  int parent;
};

class NexusPlanServer
{
public:
  NexusPlanServer();

private:
  void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg);
  void goalCallback(const geometry_msgs::PoseStamped::ConstPtr &msg);
  void tfCallback(const ros::TimerEvent &);

  bool isFree(double wx, double wy);
  int nearestNode(double x, double y);
  void publishTree();
  void publishPath(int goal_idx);

private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber map_sub_;
  ros::Subscriber goal_sub_;
  ros::Publisher tree_pub_;
  ros::Publisher path_pub_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  nav_msgs::OccupancyGrid map_;
  bool map_received_;

  std::vector<Node> tree_;

  std::string map_frame_;
  std::string base_frame_;
};
