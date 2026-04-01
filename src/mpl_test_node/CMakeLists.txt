cmake_minimum_required(VERSION 3.8)
project(mpl_test_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wno-deprecated-declarations)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(motion_primitive_library REQUIRED)
find_package(mpl_external_planner REQUIRED)
find_package(decomp_util REQUIRED)
find_package(decomp_ros_msgs REQUIRED)
find_package(decomp_ros_utils REQUIRED)
find_package(planning_ros_msgs REQUIRED)
find_package(planning_ros_utils REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(PCL REQUIRED COMPONENTS common kdtree)

set(COMMON_DEPS
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  motion_primitive_library
  decomp_util
  decomp_ros_msgs
  decomp_ros_utils
  planning_ros_msgs
  planning_ros_utils
  rosbag2_cpp
  rosbag2_storage
  tf2_eigen)

# Helper: add executable with common deps + extras
macro(add_mpl_executable NAME)
  add_executable(${NAME} src/${NAME}.cpp)
  target_include_directories(${NAME} PRIVATE
    ${EIGEN3_INCLUDE_DIRS}
    ${DECOMP_UTIL_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS})
  target_link_libraries(${NAME} ${PCL_LIBRARIES})
  ament_target_dependencies(${NAME} ${COMMON_DEPS} ${ARGN})
  install(TARGETS ${NAME} DESTINATION lib/${PROJECT_NAME})
endmacro()

add_mpl_executable(map_planner_node mpl_external_planner)
add_mpl_executable(map_replanner_node mpl_external_planner)
add_mpl_executable(distance_map_planner_node mpl_external_planner)
add_mpl_executable(ellipsoid_planner_node mpl_external_planner)
add_mpl_executable(poly_map_planner_node mpl_external_planner)
add_mpl_executable(poly_map_replanner_node mpl_external_planner)
add_mpl_executable(traj_solver_node)
add_mpl_executable(multi_robot_node mpl_external_planner)

ament_package()
