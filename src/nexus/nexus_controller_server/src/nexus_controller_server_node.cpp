#include "nexus_controller_server/nexus_controller_server.hpp"

int main(int argc, char **argv)
{
  ros::init(argc, argv, "trajectory_tracker");
  NexusControllerServer controller;
  ros::spin();
  return 0;
}
