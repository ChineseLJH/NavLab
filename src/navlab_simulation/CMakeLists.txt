cmake_minimum_required(VERSION 3.8)
project(navlab_simulation)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz_sensors_vendor REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-sensors8-imu REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(navlab_imu SHARED src/imu_system.cpp)
target_compile_features(navlab_imu PRIVATE cxx_std_17)
target_link_libraries(navlab_imu PRIVATE gz-sim8::gz-sim8 gz-sensors8::gz-sensors8-imu gz-plugin2::register)

add_library(navlab_motion SHARED src/motion_system.cpp)
target_compile_features(navlab_motion PRIVATE cxx_std_17)
target_link_libraries(navlab_motion PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)
install(TARGETS navlab_imu navlab_motion LIBRARY DESTINATION lib)

install(DIRECTORY config launch models rviz worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/follow_waypoints.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME follow_waypoints)
install(PROGRAMS scripts/lidar_mount.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME lidar_mount)

ament_package()
