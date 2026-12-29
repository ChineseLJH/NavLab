cmake_minimum_required(VERSION 3.18)
project(navlab_localization)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
# Reuse the upstream ROS wrapper's FetchContent sources when available.
foreach(dep IN ITEMS sophus tessil)
  string(TOUPPER "${dep}" upper)
  set(cache_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../build/kiss_icp/_deps/${dep}-src")
  if(EXISTS "${cache_dir}/CMakeLists.txt")
    set(FETCHCONTENT_SOURCE_DIR_${upper} "${cache_dir}" CACHE PATH "Local KISS dependency")
  endif()
endforeach()
add_subdirectory(../third_party/kiss-icp/cpp/kiss_icp kiss_core EXCLUDE_FROM_ALL)
add_library(navlab_kiss SHARED src/kiss.cpp)
target_link_libraries(navlab_kiss PRIVATE kiss_icp_pipeline)
install(TARGETS navlab_kiss LIBRARY DESTINATION lib)
install(PROGRAMS scripts/frontend_node.py DESTINATION lib/${PROJECT_NAME} RENAME frontend_node)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(OpenMP REQUIRED)
set(fastlio ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/FAST_LIO_ROS2)
set(generated ${CMAKE_CURRENT_BINARY_DIR}/fastlio)
add_custom_command(
  OUTPUT ${generated}/mapping_core.inc ${generated}/snapshot_imu.hpp ${generated}/common_lib.h
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/fastlio_core.py ${fastlio} ${generated}
  DEPENDS cmake/fastlio_core.py ${fastlio}/src/laserMapping.cpp ${fastlio}/src/IMU_Processing.hpp
          ${fastlio}/include/common_lib.h ${fastlio}/msg/Pose6D.msg
  VERBATIM)
add_library(navlab_fastlio SHARED src/fastlio.cpp ${generated}/mapping_core.inc
            ${fastlio}/include/ikd-Tree/ikd_Tree.cpp)
target_compile_features(navlab_fastlio PRIVATE cxx_std_17)
target_compile_options(navlab_fastlio PRIVATE -O2 -g0)
target_compile_definitions(navlab_fastlio PRIVATE MP_EN MP_PROC_NUM=3 ROOT_DIR="")
target_include_directories(navlab_fastlio PRIVATE ${generated} ${fastlio}/include ${PCL_INCLUDE_DIRS})
ament_target_dependencies(navlab_fastlio rclcpp nav_msgs sensor_msgs pcl_conversions)
target_link_libraries(navlab_fastlio ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)
install(TARGETS navlab_fastlio LIBRARY DESTINATION lib)

find_package(tf2_ros REQUIRED)
set(pointlio ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/point_lio_ros2)
set(point_map ${CMAKE_CURRENT_BINARY_DIR}/pointlio_map.inc)
add_custom_command(
  OUTPUT ${point_map}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/pointlio_map.py
          ${pointlio}/src/laserMapping.cpp ${point_map}
  DEPENDS cmake/pointlio_map.py ${pointlio}/src/laserMapping.cpp
  VERBATIM)
add_library(navlab_pointlio SHARED src/pointlio.cpp ${point_map}
            ${pointlio}/src/Estimator.cpp ${pointlio}/include/ikd-Tree/ikd_Tree.cpp)
target_compile_features(navlab_pointlio PRIVATE cxx_std_17)
target_compile_options(navlab_pointlio PRIVATE -O2 -g0)
target_compile_definitions(navlab_pointlio PRIVATE ROOT_DIR="")
target_include_directories(navlab_pointlio PRIVATE ${CMAKE_CURRENT_BINARY_DIR}
                           ${pointlio}/include ${pointlio}/src ${PCL_INCLUDE_DIRS})
ament_target_dependencies(navlab_pointlio rclcpp nav_msgs sensor_msgs pcl_conversions tf2_ros)
target_link_libraries(navlab_pointlio ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)
install(TARGETS navlab_pointlio LIBRARY DESTINATION lib)

set(dlio ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/direct_lidar_inertial_odometry)
set(dlio_core ${CMAKE_CURRENT_BINARY_DIR}/dlio_core.inc)
add_custom_command(
  OUTPUT ${dlio_core}
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/dlio_core.py ${dlio} ${dlio_core}
  DEPENDS cmake/dlio_core.py ${dlio}/src/dlio/odom.cc ${dlio}/include/dlio/odom.h
  VERBATIM)
find_package(PCL REQUIRED COMPONENTS registration surface filters)
add_library(navlab_dlio SHARED ${dlio}/src/nano_gicp/nanoflann.cc
            ${dlio}/src/nano_gicp/lsq_registration.cc ${dlio}/src/nano_gicp/nano_gicp.cc
            src/dlio.cpp ${dlio_core})
target_compile_features(navlab_dlio PRIVATE cxx_std_17)
target_compile_options(navlab_dlio PRIVATE -O2 -g0)
target_include_directories(navlab_dlio PRIVATE ${CMAKE_CURRENT_BINARY_DIR} ${dlio}/include ${PCL_INCLUDE_DIRS})
target_link_libraries(navlab_dlio PRIVATE ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)
install(TARGETS navlab_dlio LIBRARY DESTINATION lib)

# Scan-to-map registration is independent of the odometry frontend.
set(bbs ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/3d_bbs/bbs3d)
set(small_gicp ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/small_gicp)
set(ndt_omp ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/ndt_omp)
if(NOT EXISTS "${bbs}/src/cpu_bbs3d/bbs3d.cpp"
   OR NOT EXISTS "${small_gicp}/src/small_gicp/registration/registration_helper.cpp"
   OR NOT EXISTS "${ndt_omp}/include/pclomp/ndt_omp.h")
  message(FATAL_ERROR "Missing localization sources. Run vcs import src/third_party --skip-existing < src/third_party/third_party.repos")
endif()
# Only the upstream CPU core. Its voxel hash relies on wrapping integer multiplication.
find_package(Eigen3 REQUIRED)
add_library(navlab_bbs SHARED src/registration/bbs.cpp
            ${bbs}/src/cpu_bbs3d/bbs3d.cpp ${bbs}/src/cpu_bbs3d/voxelmaps.cpp)
target_compile_features(navlab_bbs PRIVATE cxx_std_17)
target_compile_options(navlab_bbs PRIVATE -O3 -g0 -fwrapv)
target_include_directories(navlab_bbs PRIVATE ${bbs}/include)
target_link_libraries(navlab_bbs PRIVATE Eigen3::Eigen OpenMP::OpenMP_CXX)
install(TARGETS navlab_bbs LIBRARY DESTINATION lib)
install(FILES ${bbs}/../LICENSE DESTINATION share/${PROJECT_NAME}/licenses/3d_bbs)

add_library(navlab_registration SHARED src/registration/registration.cpp
            src/registration/small_gicp.cpp src/registration/ndt.cpp
            ${small_gicp}/src/small_gicp/registration/registration_helper.cpp)
target_compile_features(navlab_registration PRIVATE cxx_std_17)
target_compile_options(navlab_registration PRIVATE -O2 -g0)
target_include_directories(navlab_registration PRIVATE ${small_gicp}/include ${ndt_omp}/include ${PCL_INCLUDE_DIRS})
target_link_libraries(navlab_registration PRIVATE ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)
install(TARGETS navlab_registration LIBRARY DESTINATION lib)
install(PROGRAMS scripts/localization_node.py DESTINATION lib/${PROJECT_NAME} RENAME localization_node)

# Optional binary GPU modules. Keep the other frontends buildable without CUDA.
set(glim_root "$ENV{NAVLAB_GLIM_ROOT}")
if(NOT glim_root)
  # Older containers used the workspace-local dependency cache.
  set(glim_root "${CMAKE_CURRENT_SOURCE_DIR}/../../build/glimdeps/root")
endif()
set(glim_ros "${glim_root}/opt/ros/jazzy")
if(EXISTS "${glim_ros}/lib/libodometry_estimation_gpu.so")
  add_library(navlab_glim SHARED src/glim.cpp)
  target_compile_features(navlab_glim PRIVATE cxx_std_17)
  target_include_directories(navlab_glim PRIVATE ${glim_ros}/include/glim ${glim_root}/usr/local/include
                             /usr/include/eigen3 /usr/include/opencv4)
  target_compile_definitions(navlab_glim PRIVATE GLIM_USE_OPENCV
      NAVLAB_GLIM_CONFIG="${CMAKE_INSTALL_PREFIX}/share/navlab_localization/config/glim")
  target_link_libraries(navlab_glim PRIVATE ${glim_ros}/lib/libodometry_estimation_gpu.so ${glim_ros}/lib/libglim.so
                        ${glim_root}/usr/local/lib/libgtsam_points.so ${glim_root}/usr/local/lib/libgtsam_points_cuda.so)
  set_target_properties(navlab_glim PROPERTIES INSTALL_RPATH "$ORIGIN/glim")
  target_link_options(navlab_glim PRIVATE -Wl,--disable-new-dtags)
  install(TARGETS navlab_glim LIBRARY DESTINATION lib)
  install(DIRECTORY ${glim_ros}/lib/ ${glim_root}/usr/local/lib/
          ${glim_root}/usr/lib/x86_64-linux-gnu/ ${glim_root}/usr/local/cuda-13.1/targets/x86_64-linux/lib/
          DESTINATION lib/glim FILES_MATCHING PATTERN "libglim.so" PATTERN "libodometry_estimation_gpu.so"
          PATTERN "libgtsam*.so*" PATTERN "libcephes-gtsam.so*" PATTERN "libmetis.so*" PATTERN "libcudart.so*")
  install(FILES ${glim_ros}/share/glim/config/config_logging.json ${glim_ros}/share/glim/config/config_preprocess.json
          ${glim_ros}/share/glim/config/config_odometry_gpu.json DESTINATION share/${PROJECT_NAME}/config/glim)
endif()
ament_package()
