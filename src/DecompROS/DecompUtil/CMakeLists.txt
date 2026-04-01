cmake_minimum_required(VERSION 3.8)
project(decomp_util)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wno-deprecated-declarations)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(BUILD_SHARED_LIBS ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

if(BUILD_TESTING)
  add_executable(test_seed_decomp test/test_seed_decomp.cpp)
  target_include_directories(test_seed_decomp PRIVATE
    ${EIGEN3_INCLUDE_DIRS}
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

  add_executable(test_line_segment test/test_line_segment.cpp)
  target_include_directories(test_line_segment PRIVATE
    ${EIGEN3_INCLUDE_DIRS}
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

  add_executable(test_ellipsoid_decomp test/test_ellipsoid_decomp.cpp)
  target_include_directories(test_ellipsoid_decomp PRIVATE
    ${EIGEN3_INCLUDE_DIRS}
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

  add_executable(test_iterative_decomp test/test_iterative_decomp.cpp)
  target_include_directories(test_iterative_decomp PRIVATE
    ${EIGEN3_INCLUDE_DIRS}
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
endif()

install(FILES
  "${PROJECT_NAME}Config.cmake"
  "${PROJECT_NAME}ConfigVersion.cmake"
  DESTINATION share/${PROJECT_NAME}/cmake)

install(DIRECTORY include/
  DESTINATION include)

ament_export_include_directories(include)

ament_package()
