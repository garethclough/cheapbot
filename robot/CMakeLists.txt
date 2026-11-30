cmake_minimum_required(VERSION 3.10.2 FATAL_ERROR)

project(room_measuring_robot)

if (NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

# Find the Gazebo_Transport library
find_package(gz-transport QUIET REQUIRED OPTIONAL_COMPONENTS log)

# ROS 2, for talking to robot_gui.py (source /opt/ros/jazzy/setup.bash first)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# JSON parsing for /robot/command (apt package libjsoncpp-dev)
find_package(jsoncpp REQUIRED)

include_directories(${CMAKE_BINARY_DIR})

# Source folders:
#   map/    building the map from scans: walls, doorways, rooms, furniture,
#           and the classes they use (Pose, Wall, Room, ...)
#   comms/  talking to Gazebo (gz-transport) and the GUI (ROS 2)
#   modes/  what the robot does over time: scanning a room, lining up with
#           the walls, driving a trip (run by explorer.cc)
# Headers are found in any of them, so #include "map.hh" works from anywhere.
include_directories(${CMAKE_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/map ${CMAKE_SOURCE_DIR}/comms
  ${CMAKE_SOURCE_DIR}/modes)

set(MAP_SOURCES
  map/map.cc
  map/wall_finder.cc
  map/doorway_finder.cc
  map/door_finder.cc
  map/room_builder.cc
  map/furniture_finder.cc
  map/geometry.cc
  map/scan_matcher.cc)

if (EXISTS "${CMAKE_SOURCE_DIR}/robot.cc")
  add_executable(robot robot.cc robot_context.cc route_planner.cc explorer.cc
    modes/scan_room_mode.cc modes/align_mode.cc modes/trip_mode.cc modes/move_and_scan_mode.cc
    comms/ros2_comms.cc comms/gazebo_comms.cc ${MAP_SOURCES})
  target_link_libraries(robot
    gz-transport::core
    rclcpp::rclcpp
    ${std_srvs_TARGETS}
    ${std_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${diagnostic_msgs_TARGETS}
    JsonCpp::JsonCpp)
endif()

# Replays a map recording (ROBOT_RECORD_MAP) without Gazebo or ROS.
add_executable(replay_map replay_map.cc ${MAP_SOURCES})

