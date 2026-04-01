cmake_minimum_required(VERSION 3.8)
project(planning_ros_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LambdaSeg.msg"
  "msg/Log.msg"
  "msg/Path.msg"
  "msg/PathArray.msg"
  "msg/Primitive.msg"
  "msg/PrimitiveArray.msg"
  "msg/Trajectory.msg"
  "msg/TrajectoryCommand.msg"
  "msg/VoxelMap.msg"
  DEPENDENCIES std_msgs geometry_msgs)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
