#include <nexus_base/nexus_base.hpp>

int main(int argc, char **argv)
{
  ros::init(argc, argv, "nexus_base");

  NexusBase nexus_base;

  ros::spin();

  return 0;
}
