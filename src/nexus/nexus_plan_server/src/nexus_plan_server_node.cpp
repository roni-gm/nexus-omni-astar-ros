#include <nexus_plan_server/nexus_plan_server.hpp>

int main(int argc, char **argv)
{
  ros::init(argc, argv, "nexus_plan_server");
  NexusPlanServer nexus_plan_server;
  ros::spin();

  return 0;
}
