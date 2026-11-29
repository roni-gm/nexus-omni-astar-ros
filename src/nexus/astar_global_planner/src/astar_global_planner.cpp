#include <astar_global_planner/astar_global_planner.hpp>

#include <pluginlib/class_list_macros.h>
#include <tf/transform_datatypes.h>
#include <tf2/utils.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <queue>
#include <sstream>
#include <utility>
#include <vector>

namespace astar_global_planner {

// ============================================================
// CONSTRUCTOR
// ============================================================

AStarGlobalPlanner::AStarGlobalPlanner(
    std::string name, costmap_2d::Costmap2DROS *costmap_ros) {
  initialize(name, costmap_ros);
}

// ============================================================
// INITIALIZE
// ============================================================

void AStarGlobalPlanner::initialize(
    std::string name, costmap_2d::Costmap2DROS *costmap_ros) {

  if (initialized_)
    return;

  if (costmap_ros == nullptr) {
    ROS_ERROR("A*: Costmap ROS pointer is null.");
    return;
  }

  private_nh_ = ros::NodeHandle("~/" + name);
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();

  // Parameter A*
  private_nh_.param("heuristic_weight", heuristic_weight_, 1.0);
  private_nh_.param("smooth_path", smooth_path_, false);
  private_nh_.param("use_spline", use_spline_, false);

  // Parameter costmap / collision
  private_nh_.param("lethal_cost", lethal_cost_, 253.0);
  private_nh_.param("cost_weight", cost_weight_, 2.0);
  private_nh_.param("collision_check_step", collision_check_step_, 0.025);
  private_nh_.param("update_threshold", update_threshold_, 0.1);
  private_nh_.param("allow_unknown", allow_unknown_, false);
  private_nh_.param("update_path", update_path_, true);

  if (costmap_ == nullptr || collision_check_step_ <= 0.0 ||
      lethal_cost_ <= 0.0 || cost_weight_ < 0.0 || heuristic_weight_ < 1.0) {
    ROS_ERROR("A*: Invalid configuration.");
    return;
  }

  reconfigure_server_ = std::make_unique<ReconfigureServer>(private_nh_);

  ReconfigureServer::CallbackType callback =
      boost::bind(&AStarGlobalPlanner::reconfigureCallback, this,
                  boost::placeholders::_1, boost::placeholders::_2);
  reconfigure_server_->setCallback(callback);

  samples_pub_ = private_nh_.advertise<visualization_msgs::Marker>("astar_expanded_nodes", 1);
  path_pub_ = private_nh_.advertise<nav_msgs::Path>("astar_path", 1);
  start_goal_pub_ = private_nh_.advertise<visualization_msgs::Marker>("astar_start_goal", 1);
  stats_pub_ = private_nh_.advertise<std_msgs::String>("astar_stats", 1);

  initialized_ = true;

  ROS_INFO("A* Global Planner initialized in frame '%s' "
           "(heuristic_weight=%.2f, smooth_path=%s).",
           global_frame_.c_str(), heuristic_weight_,
           smooth_path_ ? "true" : "false");
}

// ============================================================
// TRAVERSABILITY CHECK
// ============================================================

bool AStarGlobalPlanner::isTraversable(double wx, double wy) const {
  unsigned int mx, my;
  if (!costmap_->worldToMap(wx, wy, mx, my))
    return false;

  const unsigned char cost = costmap_->getCost(mx, my);
  if (cost == costmap_2d::NO_INFORMATION)
    return allow_unknown_;

  return static_cast<double>(cost) < lethal_cost_;
}

// ============================================================
// COLLISION CHECK
// ============================================================

bool AStarGlobalPlanner::isCollisionFree(const Point &a, const Point &b) const {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double distance = std::hypot(dx, dy);
  const int steps = std::max(
      1, static_cast<int>(std::ceil(distance / collision_check_step_)));

  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / steps;
    if (!isTraversable(a.x + t * dx, a.y + t * dy))
      return false;
  }
  return true;
}

// ============================================================
// EDGE COST
// ============================================================

double AStarGlobalPlanner::edgeCost(const Point &a, const Point &b) const {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double distance = std::hypot(dx, dy);
  const int steps = std::max(
      1, static_cast<int>(std::ceil(distance / collision_check_step_)));

  double accumulated_cost = 0.0;

  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / steps;
    unsigned int mx, my;
    if (!costmap_->worldToMap(a.x + t * dx, a.y + t * dy, mx, my))
      return std::numeric_limits<double>::infinity();

    const unsigned char cost = costmap_->getCost(mx, my);
    if (cost == costmap_2d::NO_INFORMATION) {
      if (!allow_unknown_)
        return std::numeric_limits<double>::infinity();
      continue;
    }
    if (static_cast<double>(cost) >= lethal_cost_)
      return std::numeric_limits<double>::infinity();

    accumulated_cost += static_cast<double>(cost) / 252.0;
  }

  const double average_cost = accumulated_cost / (steps + 1);
  return distance * (1.0 + cost_weight_ * average_cost);
}

// ============================================================
// LINE COLLISION CHECK
// ============================================================

bool AStarGlobalPlanner::isLineCollisionFree(
    const geometry_msgs::PoseStamped &start,
    const geometry_msgs::PoseStamped &end) {
  if (!costmap_)
    return false;
  Point a{start.pose.position.x, start.pose.position.y};
  Point b{end.pose.position.x, end.pose.position.y};
  return isCollisionFree(a, b);
}

// ============================================================
// LINE-OF-SIGHT PRUNING (A* MODIFIKASI)
// Dari titik i, cari titik j terjauh yang terlihat lurus
// (bebas tabrakan), lalu hapus semua titik di antaranya.
// ============================================================

void AStarGlobalPlanner::smoothPath(
    std::vector<geometry_msgs::PoseStamped> &path, int max_iterations) {

  if (path.size() < 3)
    return;

  for (int iteration = 0; iteration < max_iterations; ++iteration) {
    bool changed = false;
    for (std::size_t i = 0; i + 2 < path.size(); ++i) {
      for (std::size_t j = path.size() - 1; j > i + 1; --j) {
        if (!isLineCollisionFree(path[i], path[j]))
          continue;
        path.erase(path.begin() + i + 1, path.begin() + j);
        changed = true;
        break;
      }
      if (changed)
        break;
    }
    if (!changed)
      break;
  }

  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const double dx = path[i + 1].pose.position.x - path[i].pose.position.x;
    const double dy = path[i + 1].pose.position.y - path[i].pose.position.y;
    path[i].pose.orientation = tf::createQuaternionMsgFromYaw(std::atan2(dy, dx));
  }
  if (path.size() >= 2)
    path.back().pose.orientation = path[path.size() - 2].pose.orientation;
}

// ============================================================
// CUBIC CATMULL-ROM SPLINE (opsional, default off)
// ============================================================

bool AStarGlobalPlanner::smoothPathWithSpline(
    const std::vector<geometry_msgs::PoseStamped> &input,
    std::vector<geometry_msgs::PoseStamped> &output,
    int samples_per_segment) {

  output.clear();
  if (input.empty())
    return false;
  if (input.size() < 3) {
    output = input;
    return true;
  }

  samples_per_segment = std::max(2, samples_per_segment);

  auto interpolate = [](double p0, double p1, double p2, double p3, double t) {
    const double t2 = t * t;
    const double t3 = t2 * t;
    return 0.5 * (2.0 * p1 + (-p0 + p2) * t +
                  (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                  (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
  };

  output.push_back(input.front());

  for (std::size_t i = 0; i + 1 < input.size(); ++i) {
    const auto &p1 = input[i];
    const auto &p2 = input[i + 1];
    const auto &p0 = (i == 0) ? input[i] : input[i - 1];
    const auto &p3 = (i + 2 >= input.size()) ? input[i + 1] : input[i + 2];

    for (int j = 1; j <= samples_per_segment; ++j) {
      const double t = static_cast<double>(j) / samples_per_segment;
      geometry_msgs::PoseStamped pose = p1;
      pose.pose.position.x = interpolate(p0.pose.position.x, p1.pose.position.x,
                                         p2.pose.position.x, p3.pose.position.x, t);
      pose.pose.position.y = interpolate(p0.pose.position.y, p1.pose.position.y,
                                         p2.pose.position.y, p3.pose.position.y, t);
      output.push_back(pose);
    }
  }

  output.back().pose.position.x = input.back().pose.position.x;
  output.back().pose.position.y = input.back().pose.position.y;

  for (std::size_t i = 0; i + 1 < output.size(); ++i) {
    if (!isLineCollisionFree(output[i], output[i + 1])) {
      output.clear();
      return false;
    }
  }

  for (std::size_t i = 0; i + 1 < output.size(); ++i) {
    const double dx = output[i + 1].pose.position.x - output[i].pose.position.x;
    const double dy = output[i + 1].pose.position.y - output[i].pose.position.y;
    output[i].pose.orientation = tf::createQuaternionMsgFromYaw(std::atan2(dy, dx));
  }
  output.back().pose.orientation = input.back().pose.orientation;
  return true;
}

// ============================================================
// A* - MAKE PLAN
// ============================================================

bool AStarGlobalPlanner::makePlan(
    const geometry_msgs::PoseStamped &start,
    const geometry_msgs::PoseStamped &goal,
    std::vector<geometry_msgs::PoseStamped> &plan) {

  const auto planning_start = std::chrono::steady_clock::now();
  plan.clear();

  if (!initialized_ || costmap_ == nullptr) {
    ROS_ERROR("A* is not initialized.");
    return false;
  }

  if (start.header.frame_id != global_frame_ ||
      goal.header.frame_id != global_frame_) {
    ROS_ERROR("A* start and goal must use frame '%s'.", global_frame_.c_str());
    return false;
  }

  double lethal_cost, cost_weight, heuristic_weight;
  bool allow_unknown, smooth_path, use_spline;
  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    lethal_cost = lethal_cost_;
    cost_weight = cost_weight_;
    allow_unknown = allow_unknown_;
    heuristic_weight = heuristic_weight_;
    smooth_path = smooth_path_;
    use_spline = use_spline_;
  }

  const Point start_point{start.pose.position.x, start.pose.position.y};
  const Point goal_point{goal.pose.position.x, goal.pose.position.y};

  if (!isTraversable(goal_point.x, goal_point.y)) {
    ROS_WARN_THROTTLE(1.0, "A*: Goal berada di obstacle/inflasi. Pilih goal lain.");
    return false;
  }
  if (!isTraversable(start_point.x, start_point.y)) {
    ROS_WARN_THROTTLE(1.0, "A*: Sel start di zona inflasi, dianggap bebas.");
  }

  publishStartGoal(start, goal);

  if (std::hypot(goal_point.x - start_point.x, goal_point.y - start_point.y) < 1e-6) {
    plan.push_back(start);
    plan.back().pose.orientation = goal.pose.orientation;
    publishPath(plan);
    publishStats(0, 1, 0.0, 0.0, true);
    return true;
  }

  const unsigned int width = costmap_->getSizeInCellsX();
  const unsigned int height = costmap_->getSizeInCellsY();
  const double resolution = costmap_->getResolution();
  const std::size_t total_cells = static_cast<std::size_t>(width) * height;

  unsigned int start_mx, start_my, goal_mx, goal_my;
  if (!costmap_->worldToMap(start_point.x, start_point.y, start_mx, start_my) ||
      !costmap_->worldToMap(goal_point.x, goal_point.y, goal_mx, goal_my)) {
    ROS_WARN("A*: Start or goal is outside costmap.");
    return false;
  }

  const int start_id = static_cast<int>(start_my * width + start_mx);
  const int goal_id = static_cast<int>(goal_my * width + goal_mx);
  const double infinity = std::numeric_limits<double>::infinity();

  // A* data structures.
  std::vector<double> g_cost(total_cells, infinity);
  std::vector<int> parent(total_cells, -1);
  std::vector<bool> closed(total_cells, false);

  struct QueueEntry {
    double f;  // f(n) = g(n) + w * h(n)
    double g;
    int id;
    bool operator>(const QueueEntry &other) const {
      if (f == other.f) return g < other.g;
      return f > other.f;
    }
  };

  std::priority_queue<QueueEntry, std::vector<QueueEntry>,
                      std::greater<QueueEntry>> open_list;

  auto cellTraversable = [&](int id) -> bool {
    if (id < 0 || static_cast<std::size_t>(id) >= total_cells)
      return false;
    if (id == start_id)
      return true;  // sel posisi robot selalu dianggap bebas
    const unsigned int mx = static_cast<unsigned int>(id % static_cast<int>(width));
    const unsigned int my = static_cast<unsigned int>(id / static_cast<int>(width));
    const unsigned char cell_cost = costmap_->getCost(mx, my);
    if (cell_cost == costmap_2d::NO_INFORMATION)
      return allow_unknown;
    return static_cast<double>(cell_cost) < lethal_cost;
  };

  auto cellPoint = [&](int id) -> Point {
    const unsigned int mx = static_cast<unsigned int>(id % static_cast<int>(width));
    const unsigned int my = static_cast<unsigned int>(id / static_cast<int>(width));
    double wx, wy;
    costmap_->mapToWorld(mx, my, wx, wy);
    return {wx, wy};
  };

  // Heuristik octile (meter), admissible untuk grid 8-connected.
  auto heuristic = [&](int id) -> double {
    const double ddx = std::abs(id % static_cast<int>(width) - static_cast<int>(goal_mx));
    const double ddy = std::abs(id / static_cast<int>(width) - static_cast<int>(goal_my));
    const double octile = (ddx + ddy) + (std::sqrt(2.0) - 2.0) * std::min(ddx, ddy);
    return heuristic_weight * octile * resolution;
  };

  const int dx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
  const int dy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};

  auto transitionCost = [&](int from, int to) -> double {
    if (!cellTraversable(from) || !cellTraversable(to))
      return infinity;
    const Point a = cellPoint(from);
    const Point b = cellPoint(to);
    const double travel_distance = std::hypot(b.x - a.x, b.y - a.y);

    const unsigned char raw_a = costmap_->getCost(from % static_cast<int>(width),
                                                  from / static_cast<int>(width));
    const unsigned char raw_b = costmap_->getCost(to % static_cast<int>(width),
                                                  to / static_cast<int>(width));
    const double cost_a = raw_a == costmap_2d::NO_INFORMATION ? 0.0 : raw_a / 252.0;
    const double cost_b = raw_b == costmap_2d::NO_INFORMATION ? 0.0 : raw_b / 252.0;

    return travel_distance * (1.0 + cost_weight * 0.5 * (cost_a + cost_b));
  };

  auto getNeighbors = [&](int id, std::vector<int> &neighbors) {
    neighbors.clear();
    const int x = id % static_cast<int>(width);
    const int y = id / static_cast<int>(width);
    for (int i = 0; i < 8; ++i) {
      const int nx = x + dx[i];
      const int ny = y + dy[i];
      if (nx < 0 || ny < 0 || nx >= static_cast<int>(width) ||
          ny >= static_cast<int>(height))
        continue;
      const int next_id = ny * static_cast<int>(width) + nx;
      if (!cellTraversable(next_id))
        continue;
      // Cegah gerak diagonal memotong sudut obstacle.
      if (dx[i] != 0 && dy[i] != 0) {
        if (!cellTraversable(y * static_cast<int>(width) + nx) ||
            !cellTraversable(ny * static_cast<int>(width) + x))
          continue;
      }
      neighbors.push_back(next_id);
    }
  };

  // Mulai A* dari sel start.
  g_cost[start_id] = 0.0;
  open_list.push({heuristic(start_id), 0.0, start_id});

  std::size_t expanded_nodes = 0;
  std::vector<int> neighbors;

  while (!open_list.empty()) {
    const QueueEntry current = open_list.top();
    open_list.pop();
    const int current_id = current.id;

    if (closed[current_id])
      continue;
    if (current.g > g_cost[current_id] + 1e-12)
      continue;

    closed[current_id] = true;
    ++expanded_nodes;

    if (current_id == goal_id)
      break;

    getNeighbors(current_id, neighbors);

    for (const int neighbor_id : neighbors) {
      if (closed[neighbor_id])
        continue;
      const double edge_cost = transitionCost(current_id, neighbor_id);
      if (!std::isfinite(edge_cost))
        continue;

      const double tentative_g = g_cost[current_id] + edge_cost;
      if (tentative_g + 1e-12 < g_cost[neighbor_id]) {
        g_cost[neighbor_id] = tentative_g;
        parent[neighbor_id] = current_id;
        open_list.push({tentative_g + heuristic(neighbor_id), tentative_g, neighbor_id});
      }
    }
  }

  if (!closed[goal_id] || !std::isfinite(g_cost[goal_id])) {
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - planning_start).count();
    publishStats(expanded_nodes, 0, 0.0, elapsed_ms, false);
    ROS_WARN("A*: No valid path found.");
    return false;
  }

  // Rekonstruksi path dari goal ke start.
  std::vector<int> path_ids;
  int current_id = goal_id;
  path_ids.push_back(current_id);
  while (current_id != start_id) {
    current_id = parent[current_id];
    if (current_id < 0 || static_cast<std::size_t>(current_id) >= total_cells) {
      ROS_ERROR("A*: Invalid parent during path reconstruction.");
      plan.clear();
      return false;
    }
    path_ids.push_back(current_id);
    if (path_ids.size() > total_cells) {
      ROS_ERROR("A*: Path reconstruction exceeded cell count.");
      plan.clear();
      return false;
    }
  }
  std::reverse(path_ids.begin(), path_ids.end());

  plan.reserve(path_ids.size());
  for (std::size_t i = 0; i < path_ids.size(); ++i) {
    const Point p = cellPoint(path_ids[i]);
    geometry_msgs::PoseStamped pose;
    pose.header.frame_id = global_frame_;
    pose.header.stamp = ros::Time::now();
    pose.pose.position.x = p.x;
    pose.pose.position.y = p.y;
    pose.pose.position.z = 0.0;

    double yaw = tf2::getYaw(goal.pose.orientation);
    if (i + 1 < path_ids.size()) {
      const Point next = cellPoint(path_ids[i + 1]);
      yaw = std::atan2(next.y - p.y, next.x - p.x);
    }
    pose.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
    plan.push_back(pose);
  }

  plan.front() = start;
  plan.back() = goal;

  const std::size_t raw_size = plan.size();

  // Modifikasi: line-of-sight pruning.
  if (smooth_path) {
    smoothPath(plan, 100);
    ROS_INFO("A* LOS pruning: %zu -> %zu waypoints", raw_size, plan.size());
  }

  // Opsional (default off): spline.
  if (use_spline) {
    std::vector<geometry_msgs::PoseStamped> spline_path;
    if (smoothPathWithSpline(plan, spline_path, 10))
      plan.swap(spline_path);
    else
      ROS_WARN("A* spline intersects obstacle. Using collision-checked path.");
  }

  double path_length = 0.0;
  for (std::size_t i = 1; i < plan.size(); ++i) {
    path_length += std::hypot(plan[i].pose.position.x - plan[i - 1].pose.position.x,
                              plan[i].pose.position.y - plan[i - 1].pose.position.y);
  }

  std::vector<Point> expanded_points;
  expanded_points.reserve(expanded_nodes);
  for (std::size_t id = 0; id < closed.size(); ++id) {
    if (closed[id])
      expanded_points.push_back(cellPoint(static_cast<int>(id)));
  }

  publishSamples(expanded_points);
  publishPath(plan);

  const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - planning_start).count();

  publishStats(expanded_nodes, plan.size(), path_length, elapsed_ms, true);

  ROS_INFO("A* found path: w=%.2f, LOS=%s, expanded_nodes=%zu, "
           "waypoints=%zu (raw=%zu), length=%.3f m, g=%.4f, time=%.3f ms",
           heuristic_weight, smooth_path ? "on" : "off", expanded_nodes,
           plan.size(), raw_size, path_length, g_cost[goal_id], elapsed_ms);

  return true;
}

// ============================================================
// DYNAMIC RECONFIGURE
// ============================================================

void AStarGlobalPlanner::reconfigureCallback(
    astar_global_planner::AStarPlannerConfig &config, uint32_t /* level */) {

  std::lock_guard<std::mutex> lock(config_mutex_);

  heuristic_weight_ = config.heuristic_weight;
  smooth_path_ = config.smooth_path;
  use_spline_ = config.use_spline;
  cost_weight_ = config.cost_weight;
  collision_check_step_ = config.collision_check_step;
  lethal_cost_ = static_cast<double>(config.lethal_cost);
  allow_unknown_ = config.allow_unknown;
  update_path_ = config.update_path;
  update_threshold_ = config.update_threshold;

  ROS_INFO("A* reconfigured: heuristic_weight=%.2f, smooth_path=%s, "
           "use_spline=%s, cost_weight=%.2f, lethal_cost=%.0f",
           heuristic_weight_, smooth_path_ ? "true" : "false",
           use_spline_ ? "true" : "false", cost_weight_, lethal_cost_);
}

// ============================================================
// PUBLISH EXPANDED NODES
// ============================================================

void AStarGlobalPlanner::publishSamples(const std::vector<Point> &nodes) {
  visualization_msgs::Marker marker;
  marker.header.frame_id = global_frame_;
  marker.header.stamp = ros::Time::now();
  marker.ns = "astar_expanded_nodes";
  marker.id = 0;
  marker.type = visualization_msgs::Marker::SPHERE_LIST;
  marker.action = visualization_msgs::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = marker.scale.y = marker.scale.z = 0.025;
  marker.color.r = 0.0;
  marker.color.g = 0.5;
  marker.color.b = 1.0;
  marker.color.a = 0.8;

  marker.points.reserve(nodes.size());
  for (const auto &node : nodes) {
    geometry_msgs::Point point;
    point.x = node.x;
    point.y = node.y;
    point.z = 0.05;
    marker.points.push_back(point);
  }
  marker.lifetime = ros::Duration(0);
  samples_pub_.publish(marker);
}

// ============================================================
// PUBLISH START AND GOAL
// ============================================================

void AStarGlobalPlanner::publishStartGoal(
    const geometry_msgs::PoseStamped &start,
    const geometry_msgs::PoseStamped &goal) {

  visualization_msgs::Marker marker;
  marker.header.frame_id = global_frame_;
  marker.header.stamp = ros::Time::now();
  marker.ns = "astar_start_goal";
  marker.id = 0;
  marker.type = visualization_msgs::Marker::SPHERE_LIST;
  marker.action = visualization_msgs::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = marker.scale.y = marker.scale.z = 0.16;

  geometry_msgs::Point s, g;
  s.x = start.pose.position.x; s.y = start.pose.position.y; s.z = 0.10;
  g.x = goal.pose.position.x;  g.y = goal.pose.position.y;  g.z = 0.10;

  marker.points = {s, g};
  marker.colors.resize(2);
  marker.colors[0].r = 0.1; marker.colors[0].g = 1.0; marker.colors[0].b = 0.1; marker.colors[0].a = 1.0;
  marker.colors[1].r = 1.0; marker.colors[1].g = 0.1; marker.colors[1].b = 0.1; marker.colors[1].a = 1.0;

  start_goal_pub_.publish(marker);
}

// ============================================================
// PUBLISH PATH
// ============================================================

void AStarGlobalPlanner::publishPath(
    const std::vector<geometry_msgs::PoseStamped> &plan) {
  nav_msgs::Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = ros::Time::now();
  path.poses = plan;
  for (auto &pose : path.poses) {
    pose.header.frame_id = global_frame_;
    pose.header.stamp = path.header.stamp;
  }
  path_pub_.publish(path);
}

// ============================================================
// PUBLISH STATISTICS
// ============================================================

void AStarGlobalPlanner::publishStats(std::size_t expanded_nodes,
                                      std::size_t waypoints,
                                      double path_length,
                                      double planning_time_ms,
                                      bool success) {
  double w;
  bool los;
  {
    std::lock_guard<std::mutex> lock(config_mutex_);
    w = heuristic_weight_;
    los = smooth_path_;
  }

  std_msgs::String msg;
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(3)
     << "algorithm: A*"
     << ", heuristic_weight: " << w
     << ", los_pruning: " << (los ? "true" : "false")
     << ", success: " << (success ? "true" : "false")
     << ", expanded_nodes: " << expanded_nodes
     << ", waypoints: " << waypoints
     << ", path_length_m: " << path_length
     << ", planning_time_ms: " << planning_time_ms;

  msg.data = ss.str();
  stats_pub_.publish(msg);
}

} // namespace astar_global_planner

// ============================================================
// PLUGIN EXPORT
// ============================================================

PLUGINLIB_EXPORT_CLASS(astar_global_planner::AStarGlobalPlanner,
                       nav_core::BaseGlobalPlanner)
