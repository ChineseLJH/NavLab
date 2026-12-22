cmake_minimum_required(VERSION 3.8)
project(navlab_simulation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch models rviz worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/follow_waypoints.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME follow_waypoints)

ament_package()
