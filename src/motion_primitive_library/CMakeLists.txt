cmake_minimum_required(VERSION 3.8)
project(motion_primitive_library)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wno-deprecated-declarations)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(BUILD_SHARED_LIBS ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(PkgConfig REQUIRED)
PKG_CHECK_MODULES(YAMLCPP REQUIRED yaml-cpp)

add_library(poly_solver
  src/mpl_traj_solver/poly_solver.cpp
  src/mpl_traj_solver/poly_traj.cpp)
target_include_directories(poly_solver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS})

add_library(map_planner
  src/mpl_planner/map_planner.cpp)
target_include_directories(map_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  add_definitions(-DOPENCV_WINDOW=0)

  add_executable(test_traj_solver test/test_traj_solver.cpp)
  target_link_libraries(test_traj_solver poly_solver ${OpenCV_LIBS})

  add_executable(test_planner_2d test/test_planner_2d.cpp)
  target_link_libraries(test_planner_2d map_planner ${YAMLCPP_LIBRARIES} ${OpenCV_LIBS})

  add_executable(test_planner_2d_with_prior_traj test/test_planner_2d_with_prior_traj.cpp)
  target_link_libraries(test_planner_2d_with_prior_traj map_planner ${YAMLCPP_LIBRARIES} ${OpenCV_LIBS})

  add_executable(test_planner_2d_with_yaw test/test_planner_2d_with_yaw.cpp)
  target_link_libraries(test_planner_2d_with_yaw map_planner ${YAMLCPP_LIBRARIES} ${OpenCV_LIBS})

  add_executable(test_distance_map_planner_2d test/test_distance_map_planner_2d.cpp)
  target_link_libraries(test_distance_map_planner_2d map_planner ${YAMLCPP_LIBRARIES} ${OpenCV_LIBS})

  add_executable(test_distance_map_planner_2d_with_yaw test/test_distance_map_planner_2d_with_yaw.cpp)
  target_link_libraries(test_distance_map_planner_2d_with_yaw map_planner ${YAMLCPP_LIBRARIES} ${OpenCV_LIBS})

  add_executable(test_distance_map_planner_2d_iterative test/test_distance_map_planner_2d_iterative.cpp)
  target_link_libraries(test_distance_map_planner_2d_iterative map_planner ${YAMLCPP_LIBRARIES} ${OpenCV_LIBS})
endif()

install(TARGETS poly_solver map_planner
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/
  DESTINATION include)

install(EXPORT ${PROJECT_NAME}Targets
  FILE ${PROJECT_NAME}Targets.cmake
  DESTINATION share/${PROJECT_NAME}/cmake)

install(FILES
  "${PROJECT_NAME}Config.cmake"
  "${PROJECT_NAME}ConfigVersion.cmake"
  DESTINATION share/${PROJECT_NAME}/cmake)

ament_export_include_directories(include)
ament_export_libraries(poly_solver map_planner)
ament_export_targets(${PROJECT_NAME}Targets)

ament_package()
