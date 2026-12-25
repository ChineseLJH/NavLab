cmake_minimum_required(VERSION 3.18)
project(navlab_offline LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(PCL REQUIRED COMPONENTS io filters)
set(upstream "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party")
set(rtab "${CMAKE_CURRENT_BINARY_DIR}/../navlab_rtab")
add_executable(rtab rtab.cpp)
target_include_directories(rtab PRIVATE ${PCL_INCLUDE_DIRS} /usr/include/opencv4
  ${upstream}/rtabmap/corelib/include ${upstream}/rtabmap/utilite/include
  ${rtab}/corelib/src/include ${rtab}/utilite/src/include)
target_compile_definitions(rtab PRIVATE EIGEN_HAS_CXX17_OVERALIGN=0)
target_link_libraries(rtab PRIVATE ${rtab}/bin/librtabmap_core.so ${rtab}/bin/librtabmap_utilite.so
  pcl_io pcl_common opencv_core)

# HBA only needs the isolated GTSAM package, not the GLIM odometry module.
set(root "$ENV{NAVLAB_GLIM_ROOT}")
if(NOT root)
  get_filename_component(root "${CMAKE_CURRENT_SOURCE_DIR}/../../../build/glimdeps/root" ABSOLUTE)
endif()
set(deps "${root}/usr/local")
set(gen "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(GLOB headers "${upstream}/HBA/include/*.hpp")
add_custom_command(OUTPUT ${gen}/hba.cpp
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/prepare.py ${gen}
  DEPENDS prepare.py ${headers} ${upstream}/HBA/source/hba.cpp)
add_executable(hba ${gen}/hba.cpp)
target_include_directories(hba PRIVATE ${deps}/include ${PCL_INCLUDE_DIRS} ${upstream}/HBA/include)
target_compile_options(hba PRIVATE -O2 -g0)
target_link_libraries(hba PRIVATE ${deps}/lib/libgtsam.so pcl_io pcl_common pthread)
set_target_properties(hba PROPERTIES BUILD_RPATH "${deps}/lib;${root}/usr/lib/x86_64-linux-gnu")
target_link_options(hba PRIVATE -Wl,--disable-new-dtags)

# Separate native pipeline. It never consumes poses from an external frontend.
set(glim "${root}/opt/ros/jazzy")
if(EXISTS "${glim}/lib/libglobal_mapping.so")
  add_executable(glim_native EXCLUDE_FROM_ALL glim_native.cpp)
  target_include_directories(glim_native PRIVATE ${glim}/include/glim ${deps}/include /usr/include/eigen3 /usr/include/opencv4)
  target_compile_definitions(glim_native PRIVATE GLIM_USE_OPENCV)
  target_link_libraries(glim_native PRIVATE ${glim}/lib/libodometry_estimation_gpu.so
    ${glim}/lib/libsub_mapping.so ${glim}/lib/libglobal_mapping.so ${glim}/lib/libglim.so
    ${deps}/lib/libgtsam_points.so ${deps}/lib/libgtsam_points_cuda.so ${deps}/lib/libgtsam.so)
  set_target_properties(glim_native PROPERTIES BUILD_RPATH "${glim}/lib;${deps}/lib;${root}/usr/lib/x86_64-linux-gnu;${deps}/cuda-13.1/targets/x86_64-linux/lib")
  target_link_options(glim_native PRIVATE -Wl,--disable-new-dtags)
endif()
