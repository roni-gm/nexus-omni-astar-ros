#include <nexus_plan_server/astar_plan_server.hpp>

int main(int argc, char **argv)
{
  ros::init(argc, argv, "astar_plan_server");

  AStarPlanServer planner;

  ros::spin();
  return 0;
}