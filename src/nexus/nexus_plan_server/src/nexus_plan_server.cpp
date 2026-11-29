#include <nexus_plan_server/nexus_plan_server.hpp>

NexusPlanServer::NexusPlanServer()
    : pnh_("~"),
      tf_listener_(tf_buffer_),
      map_received_(false)
{
  pnh_.param<std::string>("base_frame", base_frame_, "base_footprint");
  pnh_.param<std::string>("map_frame", map_frame_, "map");
  map_sub_ = nh_.subscribe("/map", 1, &NexusPlanServer::mapCallback, this);
  goal_sub_ = nh_.subscribe("/move_base_simple/goal", 1, &NexusPlanServer::goalCallback, this);
  tree_pub_ = nh_.advertise<visualization_msgs::Marker>("/rrt_tree", 1);
  path_pub_ = nh_.advertise<nav_msgs::Path>("/rrt_path", 1);

  ROS_INFO("Subscribed to /map and /move_base_simple/goal");

  srand(time(NULL));
}

void NexusPlanServer::mapCallback(const nav_msgs::OccupancyGrid::ConstPtr &msg)
{
  ROS_INFO("Received map:");
  ROS_INFO(" Width: %d", msg->info.width);
  ROS_INFO(" Height: %d", msg->info.height);
  ROS_INFO(" Resolution: %.3f", msg->info.resolution);
  ROS_INFO(" Origin: (%.2f, %.2f)",
           msg->info.origin.position.x,
           msg->info.origin.position.y);

  map_ = *msg;
  map_received_ = true;
}

bool NexusPlanServer::isFree(double wx, double wy)
{
  int mx = (wx - map_.info.origin.position.x) / map_.info.resolution;
  int my = (wy - map_.info.origin.position.y) / map_.info.resolution;

  if (mx < 0 || my < 0 || mx >= (int)map_.info.width || my >= (int)map_.info.height)
    return false;

  int idx = my * map_.info.width + mx;
  return map_.data[idx] == 0;
}

int NexusPlanServer::nearestNode(double x, double y)
{
  double min_dist = 1e9;
  int nearest = 0;

  for (int i = 0; i < (int)tree_.size(); i++)
  {
    double dx = tree_[i].x - x;
    double dy = tree_[i].y - y;
    double dist = dx * dx + dy * dy;

    if (dist < min_dist)
    {
      min_dist = dist;
      nearest = i;
    }
  }
  return nearest;
}

void NexusPlanServer::publishTree()
{
  visualization_msgs::Marker lines;
  lines.header.frame_id = map_frame_;
  lines.header.stamp = ros::Time::now();
  lines.ns = "rrt_tree";
  lines.id = 0;
  lines.type = visualization_msgs::Marker::LINE_LIST;
  lines.action = visualization_msgs::Marker::ADD;
  lines.scale.x = 0.02;
  lines.color.r = 0.0;
  lines.color.g = 1.0;
  lines.color.b = 0.0;
  lines.color.a = 1.0;

  for (size_t i = 1; i < tree_.size(); i++)
  {
    geometry_msgs::Point p1, p2;
    p1.x = tree_[i].x;
    p1.y = tree_[i].y;
    p2.x = tree_[tree_[i].parent].x;
    p2.y = tree_[tree_[i].parent].y;

    lines.points.push_back(p1);
    lines.points.push_back(p2);
  }

  tree_pub_.publish(lines);
}
void NexusPlanServer::publishPath(int goal_idx)
{
  nav_msgs::Path path;
  path.header.frame_id = map_frame_;

  int idx = goal_idx;
  while (idx != -1)
  {
    geometry_msgs::PoseStamped pose;
    pose.header.frame_id = map_frame_;
    pose.pose.position.x = tree_[idx].x;
    pose.pose.position.y = tree_[idx].y;

    tf2::Quaternion q;
    q.setRPY(0, 0, tree_[idx].yaw);

    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();

    path.poses.push_back(pose);
    idx = tree_[idx].parent;
  }

  std::reverse(path.poses.begin(), path.poses.end());
  path_pub_.publish(path);
}

void NexusPlanServer::goalCallback(const geometry_msgs::PoseStamped::ConstPtr &goal_msg)
{
  publishPath(-1);
  ROS_INFO("Received goal:");
  ROS_INFO(" Position: (%.2f, %.2f)",
           goal_msg->pose.position.x,
           goal_msg->pose.position.y);

  ROS_INFO(" Orientation: (%.2f, %.2f, %.2f, %.2f)",
           goal_msg->pose.orientation.x,
           goal_msg->pose.orientation.y,
           goal_msg->pose.orientation.z,
           goal_msg->pose.orientation.w);

  if (!map_received_)
    return;

  geometry_msgs::TransformStamped tf =
      tf_buffer_.lookupTransform(map_frame_, base_frame_, ros::Time(0));

  double start_x = tf.transform.translation.x;
  double start_y = tf.transform.translation.y;
  double start_yaw = tf2::getYaw(tf.transform.rotation);

  double goal_x = goal_msg->pose.position.x;
  double goal_y = goal_msg->pose.position.y;
  double goal_yaw = tf2::getYaw(goal_msg->pose.orientation);

  tree_.clear();
  tree_.push_back({start_x, start_y, start_yaw, -1});

  double step_size = 0.3;
  double goal_threshold = 0.5;

  for (int iter = 0; iter < 5000; iter++)
  {
    double rand_x = map_.info.origin.position.x +
                    ((double)rand() / RAND_MAX) * map_.info.width * map_.info.resolution;
    double rand_y = map_.info.origin.position.y +
                    ((double)rand() / RAND_MAX) * map_.info.height * map_.info.resolution;

    int nearest = nearestNode(rand_x, rand_y);

    double theta = atan2(rand_y - tree_[nearest].y,
                         rand_x - tree_[nearest].x);

    Node new_node;
    new_node.x = tree_[nearest].x + step_size * cos(theta);
    new_node.y = tree_[nearest].y + step_size * sin(theta);
    new_node.yaw = theta;
    new_node.parent = nearest;

    if (!isFree(new_node.x, new_node.y))
      continue;

    tree_.push_back(new_node);

    if (iter % 10 == 0)
    {
      publishTree();
      ros::Duration(0.2).sleep();
    }

    double dx = new_node.x - goal_x;
    double dy = new_node.y - goal_y;

    double yaw_error = goal_yaw - new_node.yaw;

    while (yaw_error > M_PI)
      yaw_error -= 2 * M_PI;
    while (yaw_error < -M_PI)
      yaw_error += 2 * M_PI;

    if (sqrt(dx * dx + dy * dy) < goal_threshold)
    {
      tree_.push_back({goal_x,
                       goal_y,
                       goal_yaw,
                       (int)tree_.size() - 1});
      publishTree();
      publishPath(tree_.size() - 1);
      ROS_INFO("Path found!");
      return;
    }
  }

  ROS_WARN("No path found");
}
