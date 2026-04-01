cmake_minimum_required(VERSION 3.8)
project(planning_ros_utils)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wno-deprecated-declarations)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(motion_primitive_library REQUIRED)
find_package(planning_ros_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

# Voxel grid library
add_library(mpl_voxel_grid src/mapping_utils/voxel_grid.cpp)
target_include_directories(mpl_voxel_grid PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(mpl_voxel_grid
  motion_primitive_library
  planning_ros_msgs)

# Nodes deferred to later phases (3–5)
# TODO(Phase 3): cloud_to_map, image_to_map
# TODO(Phase 4): trajectory_extractor_node
# TODO(Phase 6): planning_rviz_plugins

install(TARGETS mpl_voxel_grid
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/
  DESTINATION include)

install(EXPORT ${PROJECT_NAME}Targets
  FILE ${PROJECT_NAME}Targets.cmake
  DESTINATION share/${PROJECT_NAME}/cmake)

ament_export_include_directories(include)
ament_export_libraries(mpl_voxel_grid)
ament_export_targets(${PROJECT_NAME}Targets)
ament_export_dependencies(
  motion_primitive_library
  planning_ros_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf2_eigen)

ament_package()
