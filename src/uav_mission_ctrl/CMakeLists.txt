cmake_minimum_required(VERSION 3.0.2)
project(uav_mission_ctrl)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  geometry_msgs
  nav_msgs
  std_msgs
)

find_package(yaml-cpp REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES uav_mission_ctrl
  CATKIN_DEPENDS roscpp mavros_msgs geometry_msgs nav_msgs std_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIR}
)

add_executable(mission_manager
  src/mission_manager.cpp
  src/path_follower.cpp
)

target_link_libraries(mission_manager
  ${catkin_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
)

add_executable(odom_adapter
  src/odom_adapter.cpp
)

target_link_libraries(odom_adapter
  ${catkin_LIBRARIES}
)

install(TARGETS mission_manager odom_adapter
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)