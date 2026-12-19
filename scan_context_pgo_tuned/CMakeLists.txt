cmake_minimum_required(VERSION 3.8)
project(scan_context_pgo_tuned)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
add_compile_options(-O3 -Wall)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io registration kdtree features search)
find_package(OpenCV REQUIRED)
find_package(GTSAM REQUIRED)
find_package(OpenMP REQUIRED)

add_executable(scan_context_pgo_tuned
  laser_posegraph_optimization.cpp
  include/scancontext/Scancontext.cpp
)
target_include_directories(scan_context_pgo_tuned PRIVATE include ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(scan_context_pgo_tuned
  rclcpp sensor_msgs nav_msgs geometry_msgs pcl_conversions
  tf2 tf2_ros tf2_geometry_msgs cv_bridge
)
target_link_libraries(scan_context_pgo_tuned
  ${PCL_LIBRARIES} ${OpenCV_LIBS} gtsam OpenMP::OpenMP_CXX
)

install(TARGETS scan_context_pgo_tuned DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS ${CMAKE_CURRENT_SOURCE_DIR}/scripts/normalize_velodyne_time.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
ament_package()
