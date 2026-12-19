cmake_minimum_required(VERSION 3.8)
project(fast_lio_queued)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-O3 -pthread)

find_package(ament_cmake REQUIRED)
find_package(fast_lio REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(PythonLibs REQUIRED)
find_package(OpenMP REQUIRED)

set(FAST_LIO_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../fast_lio")
set(FAST_LIO_OUTPUT_DIR "${CMAKE_CURRENT_BINARY_DIR}/fast_lio_output")
file(MAKE_DIRECTORY "${FAST_LIO_OUTPUT_DIR}/Log" "${FAST_LIO_OUTPUT_DIR}/PCD")

add_executable(fastlio_mapping_queued
  src/laserMapping.cpp
  ${FAST_LIO_SOURCE_DIR}/include/ikd-Tree/ikd_Tree.cpp
  ${FAST_LIO_SOURCE_DIR}/src/preprocess.cpp
)
target_include_directories(fastlio_mapping_queued PUBLIC
  ${FAST_LIO_SOURCE_DIR}/include
  ${FAST_LIO_SOURCE_DIR}/src
  ${PCL_INCLUDE_DIRS}
  ${PYTHON_INCLUDE_DIRS}
)
# Default OpenMP thread count for point matching; override at run time with -p common.mp_proc_num:=N.
set(FASTLIO_MP_PROC_NUM 4 CACHE STRING "default OpenMP threads for point matching")
target_compile_definitions(fastlio_mapping_queued PRIVATE
  ROOT_DIR="${FAST_LIO_OUTPUT_DIR}/"
  MP_EN
  MP_PROC_NUM=${FASTLIO_MP_PROC_NUM}
)
target_link_libraries(fastlio_mapping_queued
  ${PCL_LIBRARIES}
  ${PYTHON_LIBRARIES}
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
)
ament_target_dependencies(fastlio_mapping_queued
  fast_lio rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs
  visualization_msgs pcl_ros pcl_conversions livox_ros_driver2
)

install(TARGETS fastlio_mapping_queued DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ${FAST_LIO_SOURCE_DIR}/config ${FAST_LIO_SOURCE_DIR}/rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
