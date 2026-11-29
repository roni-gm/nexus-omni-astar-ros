#include <nexus_controller_server/nexus_controller_server.hpp>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/utils.h>
#include <cmath>

NexusControllerServer::NexusControllerServer()
    : pnh_("~"),
      tf_listener_(tf_buffer_),
      target_index_(0)
{
  pnh_.param<std::string>("base_frame", base_frame_, "base_footprint");
  pnh_.param<std::string>("map_frame", map_frame_, "map");
  pnh_.param("samples_", samples_, 5);
  pnh_.param("inflation_radius", inflation_radius_, 0.3);
  pnh_.param("max_shortcut_distance", max_shortcut_distance_, 0.5);
  pnh_.param("kp", kp_, 0.8);
  pnh_.param("kp_yaw", kp_yaw_, 1.0);
  pnh_.param("tolerance", tolerance_, 0.2);

  cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 1);
  smooth_path_pub_ = nh_.advertise<nav_msgs::Path>("/smoothed_path", 1);
  path_sub_ = nh_.subscribe("/rrt_path", 1, &NexusControllerServer::pathCallback, this);
  map_sub_ = nh_.subscribe("/map", 1, &NexusControllerServer::mapCallback, this);
  map_received_ = false;

  timer_ = nh_.createTimer(ros::Duration(0.05), &NexusControllerServer::controlLoop, this);
  timer_.stop();
}

void NexusControllerServer::mapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg)
{
  map_ = *msg;
  map_received_ = true;
}

void NexusControllerServer::pathCallback(const nav_msgs::Path::ConstPtr &msg)
{
  if (!map_received_)
  {
    current_path_ = *msg;
  }
  else
  {
    // current_path_ = smoothPath(*msg);
    current_path_ = splineSmooth(*msg);
    smooth_path_pub_.publish(current_path_);
  }

  target_index_ = 0;
  timer_.start();
}

bool NexusControllerServer::isFree(double wx, double wy)
{
  int mx = (wx - map_.info.origin.position.x) / map_.info.resolution;
  int my = (wy - map_.info.origin.position.y) / map_.info.resolution;

  int inflation_cells = inflation_radius_ / map_.info.resolution;

  for (int dx = -inflation_cells; dx <= inflation_cells; dx++)
  {
    for (int dy = -inflation_cells; dy <= inflation_cells; dy++)
    {
      int nx = mx + dx;
      int ny = my + dy;

      if (nx < 0 || ny < 0 ||
          nx >= (int)map_.info.width ||
          ny >= (int)map_.info.height)
        return false;

      int idx = ny * map_.info.width + nx;

      if (map_.data[idx] > 0)
        return false;
    }
  }

  return true;
}

bool NexusControllerServer::checkLine(double x1, double y1, double x2, double y2)
{
  double dx = x2 - x1;
  double dy = y2 - y1;

  double dist = std::sqrt(dx * dx + dy * dy);
  int steps = std::max(1, (int)(dist / map_.info.resolution));

  for (int i = 0; i <= steps; i++)
  {
    double t = (double)i / steps;

    double x = x1 + t * dx;
    double y = y1 + t * dy;

    if (!isFree(x, y))
      return false;
  }

  return true;
}

nav_msgs::Path NexusControllerServer::smoothPath(const nav_msgs::Path &raw_path)
{
  nav_msgs::Path smooth;
  smooth.header = raw_path.header;

  if (raw_path.poses.empty())
    return smooth;

  int i = 0;
  smooth.poses.push_back(raw_path.poses[0]);

  while (i < raw_path.poses.size() - 1)
  {
    int best = i + 1;

    for (int j = i + 1; j < raw_path.poses.size(); j++)
    {
      double x1 = raw_path.poses[i].pose.position.x;
      double y1 = raw_path.poses[i].pose.position.y;

      double x2 = raw_path.poses[j].pose.position.x;
      double y2 = raw_path.poses[j].pose.position.y;

      double dist = std::hypot(x2 - x1, y2 - y1);

      if (dist > max_shortcut_distance_)
        break;

      if (checkLine(x1, y1, x2, y2))
        best = j;
    }

    smooth.poses.push_back(raw_path.poses[best]);
    i = best;
  }

  return smooth;
}

nav_msgs::Path NexusControllerServer::splineSmooth(const nav_msgs::Path &raw_path)
{
  nav_msgs::Path smooth;
  smooth.header = raw_path.header;

  if (raw_path.poses.size() < 4)
    return raw_path;

  for (size_t i = 1; i < raw_path.poses.size() - 2; i++)
  {
    for (int j = 0; j < samples_; j++)
    {
      double t = static_cast<double>(j) / samples_;

      auto pt = catmullRom(
          raw_path.poses[i - 1],
          raw_path.poses[i],
          raw_path.poses[i + 1],
          raw_path.poses[i + 2],
          t);

      if (isFree(pt.pose.position.x, pt.pose.position.y))
        smooth.poses.push_back(pt);
    }
  }

  smooth.poses.push_back(raw_path.poses.back());

  return smooth;
}

geometry_msgs::PoseStamped NexusControllerServer::catmullRom(
    const geometry_msgs::PoseStamped &p0,
    const geometry_msgs::PoseStamped &p1,
    const geometry_msgs::PoseStamped &p2,
    const geometry_msgs::PoseStamped &p3,
    double t)
{
  geometry_msgs::PoseStamped pt;

  double t2 = t * t;
  double t3 = t2 * t;

  pt.pose.position.x = 0.5 * ((2.0 * p1.pose.position.x) +
                              (-p0.pose.position.x + p2.pose.position.x) * t +
                              (2.0 * p0.pose.position.x - 5.0 * p1.pose.position.x + 4.0 * p2.pose.position.x - p3.pose.position.x) * t2 +
                              (-p0.pose.position.x + 3.0 * p1.pose.position.x - 3.0 * p2.pose.position.x + p3.pose.position.x) * t3);

  pt.pose.position.y = 0.5 * ((2.0 * p1.pose.position.y) +
                              (-p0.pose.position.y + p2.pose.position.y) * t +
                              (2.0 * p0.pose.position.y - 5.0 * p1.pose.position.y + 4.0 * p2.pose.position.y - p3.pose.position.y) * t2 +
                              (-p0.pose.position.y + 3.0 * p1.pose.position.y - 3.0 * p2.pose.position.y + p3.pose.position.y) * t3);

  return pt;
}

void NexusControllerServer::controlLoop(const ros::TimerEvent &)
{
  if (current_path_.poses.empty() || target_index_ >= current_path_.poses.size())
    return;

  geometry_msgs::TransformStamped tf =
      tf_buffer_.lookupTransform(map_frame_, base_frame_, ros::Time(0));

  double x = tf.transform.translation.x;
  double y = tf.transform.translation.y;

  double tx = current_path_.poses[target_index_].pose.position.x;
  double ty = current_path_.poses[target_index_].pose.position.y;

  double dx = tx - x;
  double dy = ty - y;

  double dist = std::sqrt(dx * dx + dy * dy);

  if (dist < tolerance_)
  {
    target_index_++;
    return;
  }

  double robot_yaw = tf2::getYaw(tf.transform.rotation);
  double target_yaw = getYaw(current_path_.poses[current_path_.poses.size() - 1].pose.orientation);
  double yaw_error = target_yaw - robot_yaw;
  std::cout << yaw_error << "\n";
  while (yaw_error > M_PI)
    yaw_error -= 2 * M_PI;
  while (yaw_error < -M_PI)
    yaw_error += 2 * M_PI;

  geometry_msgs::Twist cmd;
  cmd.angular.z = kp_yaw_ * yaw_error;

  if (std::abs(yaw_error) < 0.05)
    cmd.angular.z = 0.0;

  double vx_global = kp_ * dx;
  double vy_global = kp_ * dy;
  double vx_local =
      cos(robot_yaw) * vx_global +
      sin(robot_yaw) * vy_global;

  double vy_local =
      -sin(robot_yaw) * vx_global +
      cos(robot_yaw) * vy_global;

  cmd.linear.x = vx_local;
  cmd.linear.y = vy_local;

  cmd_pub_.publish(cmd);

  if (dist <= tolerance_ &&
      yaw_error <= 0.1)
  {
    cmd = geometry_msgs::Twist();
    cmd_pub_.publish(cmd);
    timer_.stop();
  }
}
