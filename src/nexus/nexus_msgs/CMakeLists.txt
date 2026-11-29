cmake_minimum_required(VERSION 3.0.2)
project(nexus_msgs)

find_package(catkin REQUIRED COMPONENTS
  message_generation
)

# Declare message files
add_message_files(
  FILES
  Encoder.msg
  OdomLite.msg
  WheelCommand.msg
  WheelState.msg
)

# Generate messages with any dependencies
generate_messages()

catkin_package(
  CATKIN_DEPENDS message_runtime
)
