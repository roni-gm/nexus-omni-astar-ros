#include <nexus_plan_server/astar_plan_server.hpp>

static std::string waktuLokal(const char *fmt);

AStarPlanServer::AStarPlanServer()
    : pnh_("~"),
      tf_listener_(tf_buffer_),
      map_received_(false),
      static_dirty_(false),
      goal_active_(false),
      last_plan_time_(0, 0),
      robot_radius_(0.33),
      safety_margin_(0.05),
      heuristic_weight_(1.0),
      start_clear_radius_(0.30),
      path_step_(0.20),
      replan_interval_(0.5),
      allow_diagonal_(true),
      smooth_path_(false),
      publish_explored_(true),
      enable_replan_(true),
      scenario_("skenario1"),
      turn_threshold_deg_(10.0),
      min_dist_search_radius_(1.5)
{
  pnh_.param<std::string>(
      "base_frame", base_frame_, "base_footprint");

  pnh_.param<std::string>(
      "map_frame", map_frame_, "map");

  pnh_.param("robot_radius", robot_radius_, 0.33);
  pnh_.param("safety_margin", safety_margin_, 0.05);
  pnh_.param("heuristic_weight", heuristic_weight_, 1.0);
  pnh_.param("start_clear_radius", start_clear_radius_, 0.30);
  pnh_.param("path_step", path_step_, 0.20);
  pnh_.param("replan_interval", replan_interval_, 0.5);
  pnh_.param("allow_diagonal", allow_diagonal_, true);
  pnh_.param("smooth_path", smooth_path_, false);   // A* standar: false
  pnh_.param("publish_explored", publish_explored_, true);
  pnh_.param("enable_replan", enable_replan_, true);
  pnh_.param<std::string>("scenario", scenario_, "skenario1");
  pnh_.param("turn_threshold_deg", turn_threshold_deg_, 10.0);
  pnh_.param("min_dist_search_radius", min_dist_search_radius_, 1.5);
  // Titik LiDAR sedekat ini dengan dinding peta dianggap dinding (noise lokalisasi),
  // bukan rintangan baru.
  pnh_.param("wall_filter_radius", wall_filter_radius_, 0.15);

  const char *home = std::getenv("HOME");
  const std::string data_dir =
      std::string(home ? home : ".") + "/astar_data";
  mkdir(data_dir.c_str(), 0755);
  pnh_.param<std::string>(
      "log_file", log_file_, data_dir + "/astar_log.csv");

  session_id_ = waktuLokal("%Y%m%d_%H%M%S");
  goal_count_ = 0;
  ROS_INFO("A*: sesi data %s", session_id_.c_str());

  map_sub_ = nh_.subscribe(
      "/map", 1,
      &AStarPlanServer::mapCallback, this);

  scan_sub_ = nh_.subscribe(
      "/scan", 1,
      &AStarPlanServer::scanCallback, this);

  goal_sub_ = nh_.subscribe(
      "/move_base_simple/goal", 1,
      &AStarPlanServer::goalCallback, this);

  explored_pub_ = nh_.advertise<visualization_msgs::Marker>(
      "/astar_explored", 1, true);

  path_pub_ = nh_.advertise<nav_msgs::Path>(
      "/astar_path", 1, true);

  stats_pub_ = nh_.advertise<std_msgs::String>(
      "/astar_stats", 10);

  ROS_INFO("Nexus A* planner started");
  ROS_INFO("Waiting for map, LiDAR and goal...");
}

// ============================================================
//  Callback
// ============================================================

void AStarPlanServer::mapCallback(
    const nav_msgs::OccupancyGrid::ConstPtr &msg)
{
  map_ = *msg;
  map_received_ = true;
  static_dirty_ = true;

  ROS_INFO_ONCE("A* received map");
}

// Waktu lokal (zona waktu Jetson) dalam format strftime
static std::string waktuLokal(const char *fmt)
{
  std::time_t t = std::time(NULL);
  std::tm tm_lokal;
  localtime_r(&t, &tm_lokal);
  char buf[32];
  std::strftime(buf, sizeof(buf), fmt, &tm_lokal);
  return std::string(buf);
}

void AStarPlanServer::goalCallback(
    const geometry_msgs::PoseStamped::ConstPtr &goal_msg)
{
  if (!map_received_)
  {
    ROS_WARN("A*: map has not been received");
    return;
  }

  current_goal_ = *goal_msg;
  goal_active_ = true;
  ++goal_count_;

  planPath(current_goal_);
}

void AStarPlanServer::scanCallback(
    const sensor_msgs::LaserScan::ConstPtr &msg)
{
  if (!map_received_)
    return;

  geometry_msgs::TransformStamped tf;

  try
  {
    tf = tf_buffer_.lookupTransform(
        map_frame_,
        msg->header.frame_id,
        msg->header.stamp,
        ros::Duration(0.5));
  }
  catch (const tf2::TransformException &ex)
  {
    ROS_WARN_THROTTLE(
        2.0, "LiDAR transform failed: %s", ex.what());
    return;
  }

  std::vector<geometry_msgs::Point> new_obstacles;
  new_obstacles.reserve(msg->ranges.size());

  double angle = msg->angle_min;

  for (const float range : msg->ranges)
  {
    if (std::isfinite(range) &&
        range >= msg->range_min &&
        range <= msg->range_max)
    {
      geometry_msgs::PointStamped input;
      geometry_msgs::PointStamped output;

      input.header = msg->header;
      input.point.x = range * cos(angle);
      input.point.y = range * sin(angle);
      input.point.z = 0.0;

      tf2::doTransform(input, output, tf);

      // Titik pada sel bebas peta = penghalang yang belum ada di peta.
      if (mapCellFree(output.point.x, output.point.y) &&
          !nearMapObstacle(output.point.x, output.point.y))
      {
        geometry_msgs::Point p;
        p.x = output.point.x;
        p.y = output.point.y;
        p.z = 0.0;

        new_obstacles.push_back(p);
      }
    }

    angle += msg->angle_increment;
  }

  obstacles_.swap(new_obstacles);

  if (enable_replan_ && goal_active_ &&
      (ros::Time::now() - last_plan_time_).toSec() > replan_interval_)
  {
    if (current_path_.poses.empty())
    {
      ROS_WARN_THROTTLE(2.0, "A*: belum ada jalur, mencoba lagi...");
      planPath(current_goal_, true);
    }
    else if (pathBlocked(current_path_))
    {
      ROS_WARN("A* path blocked. Replanning...");
      planPath(current_goal_, true);
    }
  }
}

// ============================================================
//  Pengecekan ruang bebas (koordinat dunia)
// ============================================================

bool AStarPlanServer::mapCellFree(double wx, double wy)
{
  int mx, my;

  if (!map_received_ || !worldToCell(wx, wy, mx, my))
    return false;

  // Sel bebas pada peta harus bernilai 0.
  return map_.data[my * map_.info.width + mx] == 0;
}

// true jika ada sel occupied peta (>= 65) dalam radius wall_filter_radius_
bool AStarPlanServer::nearMapObstacle(double wx, double wy) const
{
  if (wall_filter_radius_ <= 0.0)
    return false;

  int cx, cy;
  if (!worldToCell(wx, wy, cx, cy))
    return false;

  const int w = static_cast<int>(map_.info.width);
  const int h = static_cast<int>(map_.info.height);
  const int r = static_cast<int>(std::ceil(wall_filter_radius_ / map_.info.resolution));

  for (int dy = -r; dy <= r; ++dy)
    for (int dx = -r; dx <= r; ++dx)
    {
      const int nx = cx + dx, ny = cy + dy;
      if (nx < 0 || ny < 0 || nx >= w || ny >= h)
        continue;
      if (map_.data[ny * w + nx] >= 65)
        return true;
    }
  return false;
}

bool AStarPlanServer::isFree(double wx, double wy)
{
  if (!mapCellFree(wx, wy))
    return false;

  double safe_distance = robot_radius_ + safety_margin_;
  double safe_distance_sq = safe_distance * safe_distance;

  for (const auto &obstacle : obstacles_)
  {
    double dx = wx - obstacle.x;
    double dy = wy - obstacle.y;

    if (dx * dx + dy * dy < safe_distance_sq)
      return false;
  }

  return true;
}

bool AStarPlanServer::segmentFree(
    double x1, double y1,
    double x2, double y2,
    double start_skip)
{
  double dx = x2 - x1;
  double dy = y2 - y1;
  double length = std::hypot(dx, dy);

  if (length < 1e-6)
    return isFree(x2, y2);

  double step = std::max(
      0.02, map_.info.resolution * 0.5);

  for (double d = std::min(start_skip, length);
       d < length;
       d += step)
  {
    double t = d / length;

    if (!isFree(x1 + t * dx, y1 + t * dy))
      return false;
  }

  return isFree(x2, y2);
}

bool AStarPlanServer::pathBlocked(const nav_msgs::Path &path)
{
  if (path.poses.size() < 2)
    return false;

  for (size_t i = 1; i < path.poses.size(); ++i)
  {
    const auto &a = path.poses[i - 1].pose.position;
    const auto &b = path.poses[i].pose.position;

    double skip = (i == 1) ? start_clear_radius_ : 0.0;

    if (!segmentFree(a.x, a.y, b.x, b.y, skip))
      return true;
  }

  return false;
}

// ============================================================
//  Grid
// ============================================================

bool AStarPlanServer::worldToCell(
    double wx, double wy, int &mx, int &my) const
{
  if (map_.info.resolution <= 0.0)
    return false;

  mx = static_cast<int>(std::floor(
      (wx - map_.info.origin.position.x) /
      map_.info.resolution));

  my = static_cast<int>(std::floor(
      (wy - map_.info.origin.position.y) /
      map_.info.resolution));

  return mx >= 0 && my >= 0 &&
         mx < static_cast<int>(map_.info.width) &&
         my < static_cast<int>(map_.info.height);
}

void AStarPlanServer::cellToWorld(
    int mx, int my, double &wx, double &wy) const
{
  wx = map_.info.origin.position.x +
       (mx + 0.5) * map_.info.resolution;

  wy = map_.info.origin.position.y +
       (my + 0.5) * map_.info.resolution;
}

// Inflasi peta statis: sel tidak bebas (occupied/unknown) diblok,
// dan sel occupied di tepi penghalang diperluas sebesar
// robot_radius + safety_margin.
void AStarPlanServer::buildStaticGrid()
{
  const int w = static_cast<int>(map_.info.width);
  const int h = static_cast<int>(map_.info.height);
  const double res = map_.info.resolution;

  static_blocked_.assign(static_cast<size_t>(w) * h, 0);

  const double safe_cells = (robot_radius_ + safety_margin_) / res;
  const int r = static_cast<int>(std::ceil(safe_cells));
  const double r_sq = safe_cells * safe_cells;

  inflate_offsets_.clear();

  for (int dy = -r; dy <= r; ++dy)
    for (int dx = -r; dx <= r; ++dx)
      if (dx * dx + dy * dy <= r_sq)
        inflate_offsets_.emplace_back(dx, dy);

  for (int y = 0; y < h; ++y)
  {
    for (int x = 0; x < w; ++x)
    {
      const int idx = y * w + x;
      const int8_t v = map_.data[idx];

      if (v == 0)
        continue;

      static_blocked_[idx] = 1;

      // Sel unknown (-1) hanya diblok, tidak diinflasi.
      if (v < 0)
        continue;

      // Hanya sel tepi yang perlu diinflasi (sel dalam sudah tertutup).
      bool boundary =
          (x == 0 || y == 0 || x == w - 1 || y == h - 1) ||
          map_.data[idx - 1] == 0 ||
          map_.data[idx + 1] == 0 ||
          map_.data[idx - w] == 0 ||
          map_.data[idx + w] == 0;

      if (!boundary)
        continue;

      for (const auto &o : inflate_offsets_)
      {
        const int nx = x + o.first;
        const int ny = y + o.second;

        if (nx >= 0 && ny >= 0 && nx < w && ny < h)
          static_blocked_[ny * w + nx] = 1;
      }
    }
  }

  static_dirty_ = false;
}

// Grid untuk satu kali perencanaan = grid statis + penghalang LiDAR.
void AStarPlanServer::buildPlanningGrid(
    double start_x, double start_y)
{
  if (static_dirty_ || static_blocked_.empty())
    buildStaticGrid();

  blocked_ = static_blocked_;

  const int w = static_cast<int>(map_.info.width);
  const int h = static_cast<int>(map_.info.height);
  const double res = map_.info.resolution;

  // Penghalang LiDAR (diinflasi dengan offset yang sama)
  for (const auto &obs : obstacles_)
  {
    // Abaikan titik LiDAR di sekitar robot (seperti start_skip pada RRT)
    if (std::hypot(obs.x - start_x, obs.y - start_y) <
        start_clear_radius_)
      continue;

    int cx, cy;

    if (!worldToCell(obs.x, obs.y, cx, cy))
      continue;

    for (const auto &o : inflate_offsets_)
    {
      const int nx = cx + o.first;
      const int ny = cy + o.second;

      if (nx >= 0 && ny >= 0 && nx < w && ny < h)
        blocked_[ny * w + nx] = 1;
    }
  }

  // Area di sekitar posisi awal dibebaskan dari inflasi
  // (hanya sel peta yang benar-benar tidak bebas yang tetap diblok),
  // agar robot yang dekat dinding tetap bisa keluar.
  int sx, sy;

  if (worldToCell(start_x, start_y, sx, sy))
  {
    const int rc = static_cast<int>(
        std::ceil(start_clear_radius_ / res));

    for (int dy = -rc; dy <= rc; ++dy)
    {
      for (int dx = -rc; dx <= rc; ++dx)
      {
        const int nx = sx + dx;
        const int ny = sy + dy;

        if (nx < 0 || ny < 0 || nx >= w || ny >= h)
          continue;

        if (std::hypot(dx * res, dy * res) > start_clear_radius_)
          continue;

        const int idx = ny * w + nx;
        blocked_[idx] = (map_.data[idx] != 0) ? 1 : 0;
      }
    }

    blocked_[sy * w + sx] = 0;
  }
}

// Bresenham pada grid: true jika semua sel di antara dua titik bebas.
bool AStarPlanServer::lineOfSight(
    int x0, int y0, int x1, int y1) const
{
  const int w = static_cast<int>(map_.info.width);

  int dx = std::abs(x1 - x0);
  int dy = std::abs(y1 - y0);
  int sx = (x0 < x1) ? 1 : -1;
  int sy = (y0 < y1) ? 1 : -1;
  int err = dx - dy;

  int x = x0;
  int y = y0;

  while (true)
  {
    if (blocked_[y * w + x])
      return false;

    if (x == x1 && y == y1)
      break;

    int e2 = 2 * err;

    if (e2 > -dy)
    {
      err -= dy;
      x += sx;
    }

    if (e2 < dx)
    {
      err += dx;
      y += sy;
    }
  }

  return true;
}

// ============================================================
//  A*
// ============================================================

// Heuristic octile (8 arah) atau Manhattan (4 arah), satuan sel.
// Admissible dan consistent untuk model biaya yang dipakai.
double AStarPlanServer::heuristic(
    int x, int y, int goal_x, int goal_y) const
{
  const double dx = std::abs(x - goal_x);
  const double dy = std::abs(y - goal_y);

  if (!allow_diagonal_)
    return heuristic_weight_ * (dx + dy);

  return heuristic_weight_ *
         ((dx + dy) + (M_SQRT2 - 2.0) * std::min(dx, dy));
}

// String-pulling: hapus waypoint perantara yang tidak diperlukan.
std::vector<int> AStarPlanServer::smoothCells(
    const std::vector<int> &cells) const
{
  if (cells.size() < 3)
    return cells;

  const int w = static_cast<int>(map_.info.width);

  std::vector<int> result;
  result.push_back(cells.front());

  size_t i = 0;

  while (i < cells.size() - 1)
  {
    size_t j = cells.size() - 1;

    while (j > i + 1 &&
           !lineOfSight(cells[i] % w, cells[i] / w,
                        cells[j] % w, cells[j] / w))
      --j;

    result.push_back(cells[j]);
    i = j;
  }

  return result;
}

void AStarPlanServer::planPath(
    const geometry_msgs::PoseStamped &goal,
    bool is_replan)
{
  if (!map_received_)
    return;

  // Parameter dibaca ulang tiap perencanaan, sehingga mode dan nama
  // skenario bisa diganti dengan "rosparam set" tanpa restart node.
  pnh_.getParam("heuristic_weight", heuristic_weight_);
  pnh_.getParam("smooth_path", smooth_path_);
  pnh_.getParam("scenario", scenario_);

  last_plan_time_ = ros::Time::now();
  const ros::WallTime t_total0 = ros::WallTime::now();

  geometry_msgs::TransformStamped tf;

  try
  {
    tf = tf_buffer_.lookupTransform(
        map_frame_,
        base_frame_,
        ros::Time(0),
        ros::Duration(0.5));
  }
  catch (const tf2::TransformException &ex)
  {
    ROS_WARN("Cannot get robot pose: %s", ex.what());
    return;
  }

  const double start_x = tf.transform.translation.x;
  const double start_y = tf.transform.translation.y;
  const double start_yaw = tf2::getYaw(tf.transform.rotation);

  const double goal_x = goal.pose.position.x;
  const double goal_y = goal.pose.position.y;
  const double goal_yaw = tf2::getYaw(goal.pose.orientation);

  const std::vector<geometry_msgs::Point> empty_path;

  buildPlanningGrid(start_x, start_y);

  const int w = static_cast<int>(map_.info.width);
  const int h = static_cast<int>(map_.info.height);
  const double res = map_.info.resolution;

  int sx, sy, gx, gy;

  if (!worldToCell(start_x, start_y, sx, sy))
  {
    ROS_WARN("A*: robot is outside the map");
    publishPath(empty_path, start_yaw, goal_yaw);
    return;
  }

  if (!worldToCell(goal_x, goal_y, gx, gy) ||
      blocked_[gy * w + gx])
  {
    if (is_replan)
    {
      ROS_WARN_THROTTLE(2.0, "A*: goal tertutup rintangan, jalur lama tetap dipakai, coba lagi");
      return;
    }
    ROS_WARN("Goal is occupied, unknown, or too close to an obstacle");
    publishPath(empty_path, start_yaw, goal_yaw);
    logMetrics(false, is_replan, start_x, start_y, goal_x, goal_y,
               0.0, (ros::WallTime::now() - t_total0).toSec() * 1000.0,
               0, empty_path, empty_path);
    return;
  }

  const int start_idx = sy * w + sx;
  const int goal_idx = gy * w + gx;
  const size_t total = static_cast<size_t>(w) * h;

  const double INF = std::numeric_limits<double>::infinity();

  std::vector<double> g_cost(total, INF);
  std::vector<int> parent(total, -1);
  std::vector<uint8_t> closed(total, 0);

  std::priority_queue<OpenNode,
                      std::vector<OpenNode>,
                      OpenCompare> open;

  // Tetangga: 4 arah lurus dulu, lalu 4 diagonal
  static const int dxs[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static const int dys[8] = {0, 0, 1, -1, 1, -1, 1, -1};

  const int n_dir = allow_diagonal_ ? 8 : 4;

  g_cost[start_idx] = 0.0;

  double h0 = heuristic(sx, sy, gx, gy);
  open.push({h0, h0, start_idx});

  bool found = false;
  int expansions = 0;

  // Waktu pencarian = durasi loop A* saja
  const ros::WallTime t_search0 = ros::WallTime::now();

  while (!open.empty())
  {
    const OpenNode cur = open.top();
    open.pop();

    if (closed[cur.idx])
      continue;  // entri usang (sudah ada jalur lebih murah)

    closed[cur.idx] = 1;
    ++expansions;

    if (cur.idx == goal_idx)
    {
      found = true;
      break;
    }

    const int cx = cur.idx % w;
    const int cy = cur.idx / w;

    for (int d = 0; d < n_dir; ++d)
    {
      const int nx = cx + dxs[d];
      const int ny = cy + dys[d];

      if (nx < 0 || ny < 0 || nx >= w || ny >= h)
        continue;

      const int nidx = ny * w + nx;

      if (closed[nidx] || blocked_[nidx])
        continue;

      const bool diagonal = (dxs[d] != 0 && dys[d] != 0);

      // Cegah memotong sudut penghalang pada gerak diagonal
      if (diagonal &&
          (blocked_[cy * w + nx] || blocked_[ny * w + cx]))
        continue;

      const double step_cost = diagonal ? M_SQRT2 : 1.0;
      const double new_g = g_cost[cur.idx] + step_cost;

      if (new_g < g_cost[nidx])
      {
        g_cost[nidx] = new_g;
        parent[nidx] = cur.idx;

        const double hh = heuristic(nx, ny, gx, gy);
        open.push({new_g + hh, hh, nidx});
      }
    }
  }

  const double search_ms =
      (ros::WallTime::now() - t_search0).toSec() * 1000.0;

  if (publish_explored_)
    publishExplored(closed);

  if (!found && is_replan)
  {
    ROS_WARN_THROTTLE(2.0, "A*: replan gagal, jalur lama tetap dipakai, coba lagi");
    return;
  }

  if (!found)
  {
    ROS_WARN("A* could not find a collision-free path");
    publishPath(empty_path, start_yaw, goal_yaw);
    logMetrics(false, is_replan, start_x, start_y, goal_x, goal_y,
               search_ms,
               (ros::WallTime::now() - t_total0).toSec() * 1000.0,
               expansions, empty_path, empty_path);
    return;
  }

  // Rekonstruksi jalur dari goal ke start
  std::vector<int> cells;

  for (int idx = goal_idx; idx != -1; idx = parent[idx])
    cells.push_back(idx);

  std::reverse(cells.begin(), cells.end());

  if (smooth_path_)
    cells = smoothCells(cells);

  std::vector<geometry_msgs::Point> pts;
  pts.reserve(cells.size());

  for (const int idx : cells)
  {
    geometry_msgs::Point p;
    cellToWorld(idx % w, idx / w, p.x, p.y);
    p.z = 0.0;
    pts.push_back(p);
  }

  // Salinan pusat sel (untuk hitung titik belok tanpa efek offset start/goal)
  const std::vector<geometry_msgs::Point> cell_pts = pts;

  // Titik awal & akhir memakai posisi sebenarnya (bukan pusat sel)
  pts.front().x = start_x;
  pts.front().y = start_y;
  pts.back().x = goal_x;
  pts.back().y = goal_y;

  double length = 0.0;

  for (size_t i = 1; i < pts.size(); ++i)
    length += std::hypot(pts[i].x - pts[i - 1].x,
                         pts[i].y - pts[i - 1].y);

  publishPath(pts, start_yaw, goal_yaw);

  logMetrics(true, is_replan, start_x, start_y, goal_x, goal_y,
             search_ms,
             (ros::WallTime::now() - t_total0).toSec() * 1000.0,
             expansions, pts, cell_pts);

  ROS_INFO("A* path found: %zu waypoints, %.2f m, %d expansions "
           "(grid cost %.2f m)",
           pts.size(), length, expansions,
           g_cost[goal_idx] * res);
}

// ============================================================
//  Publish
// ============================================================

void AStarPlanServer::publishExplored(
    const std::vector<uint8_t> &closed)
{
  visualization_msgs::Marker points;

  points.header.frame_id = map_frame_;
  points.header.stamp = ros::Time::now();
  points.ns = "astar_explored";
  points.id = 0;
  points.type = visualization_msgs::Marker::POINTS;
  points.action = visualization_msgs::Marker::ADD;

  points.pose.orientation.w = 1.0;
  points.scale.x = std::max(0.02, map_.info.resolution * 0.8);
  points.scale.y = points.scale.x;
  points.color.r = 0.0;
  points.color.g = 0.6;
  points.color.b = 1.0;
  points.color.a = 0.6;

  const int w = static_cast<int>(map_.info.width);

  for (size_t i = 0; i < closed.size(); ++i)
  {
    if (!closed[i])
      continue;

    geometry_msgs::Point p;
    cellToWorld(static_cast<int>(i % w),
                static_cast<int>(i / w), p.x, p.y);
    p.z = 0.0;

    points.points.push_back(p);
  }

  explored_pub_.publish(points);
}

void AStarPlanServer::publishPath(
    const std::vector<geometry_msgs::Point> &pts,
    double start_yaw,
    double goal_yaw)
{
  nav_msgs::Path path;
  path.header.frame_id = map_frame_;
  path.header.stamp = ros::Time::now();

  if (pts.empty())
  {
    current_path_ = path;
    path_pub_.publish(current_path_);
    return;
  }

  auto addPose = [&](double x, double y, double yaw)
  {
    geometry_msgs::PoseStamped pose;
    pose.header = path.header;

    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);

    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();

    path.poses.push_back(pose);
  };

  addPose(pts.front().x, pts.front().y, start_yaw);

  // Interpolasi tiap segmen agar jalur rapat (path_step_ meter)
  for (size_t i = 1; i < pts.size(); ++i)
  {
    const double x0 = pts[i - 1].x;
    const double y0 = pts[i - 1].y;
    const double dx = pts[i].x - x0;
    const double dy = pts[i].y - y0;
    const double len = std::hypot(dx, dy);
    const double yaw = std::atan2(dy, dx);

    int n = 1;

    if (path_step_ > 0.0)
      n = std::max(1, static_cast<int>(std::ceil(len / path_step_)));

    for (int k = 1; k <= n; ++k)
    {
      const double t = static_cast<double>(k) / n;
      const bool last = (i == pts.size() - 1 && k == n);

      addPose(x0 + t * dx,
              y0 + t * dy,
              last ? goal_yaw : yaw);
    }
  }

  current_path_ = path;
  path_pub_.publish(current_path_);
}

// ============================================================
//  Metrik pengujian
// ============================================================

// Titik belok: perubahan arah antar segmen > turn_threshold_deg_
int AStarPlanServer::countTurns(
    const std::vector<geometry_msgs::Point> &pts) const
{
  const double thr = turn_threshold_deg_ * M_PI / 180.0;
  int turns = 0;
  bool has_prev = false;
  double prev = 0.0;

  for (size_t i = 1; i < pts.size(); ++i)
  {
    const double dx = pts[i].x - pts[i - 1].x;
    const double dy = pts[i].y - pts[i - 1].y;

    if (std::hypot(dx, dy) < 1e-6)
      continue;

    const double heading = std::atan2(dy, dx);

    if (has_prev)
    {
      const double d = std::fabs(std::atan2(std::sin(heading - prev),
                                            std::cos(heading - prev)));
      if (d > thr)
        ++turns;
    }

    prev = heading;
    has_prev = true;
  }

  return turns;
}

// Jarak minimum (m) dari lintasan ke rintangan: sel occupied peta
// (nilai >= 65) dan titik LiDAR. Lintasan disampel tiap 0,025 m.
double AStarPlanServer::minObstacleDistance(
    const std::vector<geometry_msgs::Point> &pts) const
{
  if (pts.empty())
    return 0.0;

  const int w = static_cast<int>(map_.info.width);
  const int h = static_cast<int>(map_.info.height);
  const double res = map_.info.resolution;
  const int r = static_cast<int>(std::ceil(min_dist_search_radius_ / res));
  const double step = 0.025;

  double best = std::numeric_limits<double>::infinity();

  auto check = [&](double x, double y)
  {
    int cx, cy;

    if (worldToCell(x, y, cx, cy))
    {
      for (int dy = -r; dy <= r; ++dy)
      {
        for (int dx = -r; dx <= r; ++dx)
        {
          const int nx = cx + dx;
          const int ny = cy + dy;

          if (nx < 0 || ny < 0 || nx >= w || ny >= h)
            continue;

          if (map_.data[ny * w + nx] < 65)
            continue;

          double ox, oy;
          cellToWorld(nx, ny, ox, oy);
          best = std::min(best, std::hypot(ox - x, oy - y));
        }
      }
    }

    for (const auto &o : obstacles_)
      best = std::min(best, std::hypot(o.x - x, o.y - y));
  };

  check(pts.front().x, pts.front().y);

  for (size_t i = 1; i < pts.size(); ++i)
  {
    const double x0 = pts[i - 1].x;
    const double y0 = pts[i - 1].y;
    const double dx = pts[i].x - x0;
    const double dy = pts[i].y - y0;
    const int n = std::max(1, static_cast<int>(
                                  std::ceil(std::hypot(dx, dy) / step)));

    for (int k = 1; k <= n; ++k)
    {
      const double t = static_cast<double>(k) / n;
      check(x0 + t * dx, y0 + t * dy);
    }
  }

  // Tidak ada rintangan dalam radius pencarian
  if (!std::isfinite(best))
    best = min_dist_search_radius_;

  return best;
}

// Tulis satu baris data ke CSV dan publish ke /astar_stats
void AStarPlanServer::logMetrics(
    bool success, bool is_replan,
    double start_x, double start_y,
    double goal_x, double goal_y,
    double search_ms, double total_ms,
    int expansions,
    const std::vector<geometry_msgs::Point> &pts,
    const std::vector<geometry_msgs::Point> &cell_pts)
{
  double length = 0.0;

  for (size_t i = 1; i < pts.size(); ++i)
    length += std::hypot(pts[i].x - pts[i - 1].x,
                         pts[i].y - pts[i - 1].y);

  const int waypoints = static_cast<int>(pts.size());
  const int turns = success ? countTurns(cell_pts) : 0;
  const double dmin = success ? minObstacleDistance(pts) : 0.0;
  const bool collision = success && (dmin < robot_radius_);
  const double straight = std::hypot(goal_x - start_x, goal_y - start_y);

  // Header ditulis jika file belum ada / masih kosong
  bool need_header = true;
  {
    std::ifstream in(log_file_.c_str());
    std::string first;
    if (in.good() && std::getline(in, first) && !first.empty())
    {
      need_header = false;
      if (first.compare(0, 8, "tanggal,") != 0)   // format lama
      {
        in.close();
        const std::string lama = log_file_.substr(0, log_file_.size() - 4) +
                                 "_lama_" + session_id_ + ".csv";
        std::rename(log_file_.c_str(), lama.c_str());
        ROS_WARN("A*: format CSV lama disimpan ke %s", lama.c_str());
        need_header = true;
      }
    }
  }

  std::ofstream out(log_file_.c_str(), std::ios::app);

  if (!out.is_open())
  {
    ROS_WARN("A*: cannot open log file %s", log_file_.c_str());
  }
  else
  {
    if (need_header)
      out << "tanggal,jam,sesi,goal_ke,skenario,heuristic_weight,smooth_path,replan,sukses,"
             "start_x,start_y,goal_x,goal_y,jarak_garis_lurus_m,"
             "waktu_pencarian_ms,waktu_total_ms,node_dieksplorasi,"
             "panjang_jalur_m,jumlah_waypoint,jumlah_titik_belok,"
             "jarak_min_rintangan_m,tabrakan\n";

    out.setf(std::ios::fixed);
    out.precision(3);
    out << waktuLokal("%Y-%m-%d") << ","
        << waktuLokal("%H:%M:%S") << ","
        << session_id_ << ","
        << goal_count_ << ","
        << scenario_ << ","
        << heuristic_weight_ << ","
        << (smooth_path_ ? "true" : "false") << ","
        << (is_replan ? "true" : "false") << ","
        << (success ? "true" : "false") << ","
        << start_x << "," << start_y << ","
        << goal_x << "," << goal_y << ","
        << straight << ","
        << search_ms << "," << total_ms << ","
        << expansions << ","
        << length << ","
        << waypoints << ","
        << turns << ","
        << dmin << ","
        << (collision ? "Ya" : "Tidak") << "\n";
  }

  std::ostringstream ss;
  ss.setf(std::ios::fixed);
  ss.precision(3);
  ss << "sesi: " << session_id_
     << ", goal_ke: " << goal_count_
     << ", skenario: " << scenario_
     << ", heuristic_weight: " << heuristic_weight_
     << ", smooth_path: " << (smooth_path_ ? "true" : "false")
     << ", replan: " << (is_replan ? "true" : "false")
     << ", sukses: " << (success ? "true" : "false")
     << ", waktu_pencarian_ms: " << search_ms
     << ", node: " << expansions
     << ", panjang_m: " << length
     << ", waypoint: " << waypoints
     << ", titik_belok: " << turns
     << ", jarak_min_m: " << dmin
     << ", tabrakan: " << (collision ? "Ya" : "Tidak");

  std_msgs::String msg;
  msg.data = ss.str();
  stats_pub_.publish(msg);

  ROS_INFO("A* data: %s", msg.data.c_str());
}
