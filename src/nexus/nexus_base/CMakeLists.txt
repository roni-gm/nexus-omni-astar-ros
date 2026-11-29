cmake_minimum_required(VERSION 3.0.2)
project(nexus_base)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  nexus_msgs
  nexus_kinematics
  tf
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES nexus_base
  CATKIN_DEPENDS roscpp nexus_msgs nexus_kinematics tf
)

###########
## Build ##
###########

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Library nexus_base
add_library(${PROJECT_NAME}
  src/nexus_base.cpp
)
add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

## Node utama base (kinematika + PID motor)
add_executable(${PROJECT_NAME}_node src/nexus_base_node.cpp)
add_dependencies(${PROJECT_NAME}_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME}_node
  ${catkin_LIBRARIES}
  ${PROJECT_NAME}
)

## Node odometri  (TAMBAHAN: sebelumnya tidak di-build)
add_executable(odom_node src/odom_node.cpp)
add_dependencies(odom_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(odom_node
  ${catkin_LIBRARIES}
  ${PROJECT_NAME}
)

#############
## Install ##
#############

install(TARGETS ${PROJECT_NAME}_node odom_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)