#pragma once

#include <ros/ros.h>

#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Path.h>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/Point.h>

#include <sensor_msgs/LaserScan.h>
#include <visualization_msgs/Marker.h>
#include <std_msgs/String.h>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <vector>
#include <queue>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <string>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <cstdlib>
#include <sys/stat.h>
#include <ctime>
#include <cstdio>

class AStarPlanServer
{
public:
  AStarPlanServer();

private:
  // Elemen open list: f = g + w*h, h dipakai sebagai tie-breaker
  struct OpenNode
  {
    double f;
    double h;
    int idx;
  };

  struct OpenCompare
  {
    bool operator()(const OpenNode &a, const OpenNode &b) const
    {
      if (std::fabs(a.f - b.f) > 1e-9)
        return a.f > b.f;
      return a.h > b.h;
    }
  };

  // ---------- Callback ----------
  void mapCallback(
      const nav_msgs::OccupancyGrid::ConstPtr &msg);

  void goalCallback(
      const geometry_msgs::PoseStamped::ConstPtr &msg);

  void scanCallback(
      const sensor_msgs::LaserScan::ConstPtr &msg);

  // ---------- Pengecekan ruang bebas (koordinat dunia) ----------
  bool mapCellFree(double wx, double wy);

  bool nearMapObstacle(double wx, double wy) const;

  bool isFree(double wx, double wy);

  bool segmentFree(
      double x1, double y1,
      double x2, double y2,
      double start_skip = 0.0);

  bool pathBlocked(const nav_msgs::Path &path);

  // ---------- Grid ----------
  bool worldToCell(
      double wx, double wy, int &mx, int &my) const;

  void cellToWorld(
      int mx, int my, double &wx, double &wy) const;

  void buildStaticGrid();

  void buildPlanningGrid(double start_x, double start_y);

  bool lineOfSight(
      int x0, int y0, int x1, int y1) const;

  // ---------- A* ----------
  double heuristic(
      int x, int y, int goal_x, int goal_y) const;

  std::vector<int> smoothCells(
      const std::vector<int> &cells) const;

  void planPath(
      const geometry_msgs::PoseStamped &goal,
      bool is_replan = false);

  // ---------- Metrik pengujian (data tugas akhir) ----------
  int countTurns(
      const std::vector<geometry_msgs::Point> &pts) const;

  double minObstacleDistance(
      const std::vector<geometry_msgs::Point> &pts) const;

  void logMetrics(
      bool success, bool is_replan,
      double start_x, double start_y,
      double goal_x, double goal_y,
      double search_ms, double total_ms,
      int expansions,
      const std::vector<geometry_msgs::Point> &pts,
      const std::vector<geometry_msgs::Point> &cell_pts);

  // ---------- Publish ----------
  void publishExplored(
      const std::vector<uint8_t> &closed);

  void publishPath(
      const std::vector<geometry_msgs::Point> &pts,
      double start_yaw,
      double goal_yaw);

private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  ros::Subscriber map_sub_;
  ros::Subscriber goal_sub_;
  ros::Subscriber scan_sub_;

  ros::Publisher explored_pub_;
  ros::Publisher path_pub_;
  ros::Publisher stats_pub_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  nav_msgs::OccupancyGrid map_;
  bool map_received_;

  // Grid hasil inflasi peta (statis) dan grid per-perencanaan (+ LiDAR)
  std::vector<uint8_t> static_blocked_;
  std::vector<uint8_t> blocked_;
  std::vector<std::pair<int, int>> inflate_offsets_;
  bool static_dirty_;

  nav_msgs::Path current_path_;

  std::vector<geometry_msgs::Point> obstacles_;

  geometry_msgs::PoseStamped current_goal_;

  bool goal_active_;

  ros::Time last_plan_time_;

  std::string map_frame_;
  std::string base_frame_;

  double robot_radius_;
  double safety_margin_;
  double heuristic_weight_;
  double start_clear_radius_;
  double path_step_;
  double replan_interval_;

  bool allow_diagonal_;
  bool smooth_path_;
  bool publish_explored_;
  bool enable_replan_;

  // Pengujian
  std::string scenario_;
  std::string session_id_;   // waktu node dijalankan (YYYYmmdd_HHMMSS)
  int goal_count_;           // goal ke-berapa dalam sesi ini
  std::string log_file_;
  double turn_threshold_deg_;
  double min_dist_search_radius_;
  double wall_filter_radius_;
};