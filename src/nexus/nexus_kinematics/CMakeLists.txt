cmake_minimum_required(VERSION 3.0.2)
project(nexus_kinematics)


find_package(catkin REQUIRED COMPONENTS
  nav_msgs
  nexus_msgs
  std_msgs
)

find_package(Eigen3 REQUIRED)


catkin_package(
 INCLUDE_DIRS include
 LIBRARIES nexus_kinematics

)


include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Declare a C++ library
add_library(${PROJECT_NAME}
  src/nexus_kinematics.cpp src/wheel.cpp
)

target_link_libraries(${PROJECT_NAME}
${CATKIN_LIBRARIES}
Eigen3::Eigen
)


## Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  # FILES_MATCHING PATTERN "*.hpp"
  # PATTERN ".svn" EXCLUDE
)


enable_testing()

add_executable(test_nexus_kinematics
  test/test_nexus_kinematics.cpp
)
target_link_libraries(test_nexus_kinematics
  nexus_kinematics
  m          # libm — explicit link needed on some GCC 7 toolchains
)
add_test(NAME nexus_kinematics_tests COMMAND test_nexus_kinematics)

