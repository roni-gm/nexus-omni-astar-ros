#pragma once

#include <costmap_2d/costmap_2d.h>
#include <costmap_2d/costmap_2d_ros.h>
#include <nav_core/base_global_planner.h>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>

#include <ros/ros.h>

#include <dynamic_reconfigure/server.h>
#include <astar_global_planner/AStarPlannerConfig.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace astar_global_planner
{

class AStarGlobalPlanner : public nav_core::BaseGlobalPlanner
{
public:
    AStarGlobalPlanner() = default;
    AStarGlobalPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros);

    void initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros) override;

    bool makePlan(const geometry_msgs::PoseStamped& start,
                  const geometry_msgs::PoseStamped& goal,
                  std::vector<geometry_msgs::PoseStamped>& plan) override;

private:
    struct Point { double x; double y; };

    bool isTraversable(double wx, double wy) const;
    bool isCollisionFree(const Point& a, const Point& b) const;
    double edgeCost(const Point& a, const Point& b) const;
    bool isLineCollisionFree(const geometry_msgs::PoseStamped& start,
                             const geometry_msgs::PoseStamped& end);

    void smoothPath(std::vector<geometry_msgs::PoseStamped>& path, int max_iterations);
    bool smoothPathWithSpline(const std::vector<geometry_msgs::PoseStamped>& input,
                              std::vector<geometry_msgs::PoseStamped>& output,
                              int samples_per_segment = 10);

    using ReconfigureServer =
        dynamic_reconfigure::Server<astar_global_planner::AStarPlannerConfig>;
    void reconfigureCallback(astar_global_planner::AStarPlannerConfig& config, uint32_t level);
    std::unique_ptr<ReconfigureServer> reconfigure_server_;
    std::mutex config_mutex_;

    ros::Publisher samples_pub_;
    ros::Publisher path_pub_;
    ros::Publisher start_goal_pub_;
    ros::Publisher stats_pub_;

    void publishSamples(const std::vector<Point>& nodes);
    void publishStartGoal(const geometry_msgs::PoseStamped& start,
                          const geometry_msgs::PoseStamped& goal);
    void publishPath(const std::vector<geometry_msgs::PoseStamped>& plan);
    void publishStats(std::size_t expanded_nodes, std::size_t waypoints,
                      double path_length, double planning_time_ms, bool success);

    bool initialized_{false};
    ros::NodeHandle private_nh_;
    costmap_2d::Costmap2DROS* costmap_ros_{nullptr};
    costmap_2d::Costmap2D* costmap_{nullptr};
    std::string global_frame_;

    // A* parameters
    double heuristic_weight_{1.0};
    bool smooth_path_{false};
    bool use_spline_{false};

    // Costmap / collision parameters
    double lethal_cost_{253.0};
    double cost_weight_{2.0};
    double collision_check_step_{0.025};
    double update_threshold_{0.1};
    bool allow_unknown_{false};
    bool update_path_{true};
};

} // namespace astar_global_planner
