#include <mpl_planner/planner/map_planner.h>
#include <mpl_traj_solver/traj_solver.h>
#include <planning_ros_msgs/msg/voxel_map.hpp>
#include <planning_ros_utils/data_ros_utils.h>
#include <planning_ros_utils/primitive_ros_utils.h>
#include <rclcpp/rclcpp.hpp>

#include "bag_reader.hpp"

void setMap(std::shared_ptr<MPL::VoxelMapUtil> &map_util,
            const planning_ros_msgs::msg::VoxelMap &msg) {
  Vec3f ori(msg.origin.x, msg.origin.y, msg.origin.z);
  Vec3i dim(msg.dim.x, msg.dim.y, msg.dim.z);
  decimal_t res = msg.resolution;
  std::vector<signed char> map = msg.data;

  map_util->setMap(ori, dim, map, res);
}

void getMap(std::shared_ptr<MPL::VoxelMapUtil> &map_util,
            planning_ros_msgs::msg::VoxelMap &map) {
  Vec3f ori = map_util->getOrigin();
  Vec3i dim = map_util->getDim();
  decimal_t res = map_util->getRes();

  map.origin.x = ori(0);
  map.origin.y = ori(1);
  map.origin.z = ori(2);

  map.dim.x = dim(0);
  map.dim.y = dim(1);
  map.dim.z = dim(2);
  map.resolution = res;

  map.data = map_util->getMap();
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("map_planner_node");

  auto map_pub =
      node->create_publisher<planning_ros_msgs::msg::VoxelMap>("~/voxel_map", rclcpp::QoS(1).transient_local());
  auto sg_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("~/start_and_goal", rclcpp::QoS(1).transient_local());
  auto cloud_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("~/cloud", rclcpp::QoS(1).transient_local());
  auto prs_pub =
      node->create_publisher<planning_ros_msgs::msg::PrimitiveArray>("~/primitives", rclcpp::QoS(1).transient_local());
  auto traj_pub =
      node->create_publisher<planning_ros_msgs::msg::Trajectory>("~/trajectory", rclcpp::QoS(1).transient_local());
  auto refined_traj_pub =
      node->create_publisher<planning_ros_msgs::msg::Trajectory>("~/trajectory_refined", rclcpp::QoS(1).transient_local());

  // Standard header
  std_msgs::msg::Header header;
  header.frame_id = std::string("map");

  // Read map from bag file
  std::string file_name = node->declare_parameter("file", std::string("voxel_map"));
  std::string topic_name = node->declare_parameter("topic", std::string("voxel_map"));
  planning_ros_msgs::msg::VoxelMap map =
      read_bag<planning_ros_msgs::msg::VoxelMap>(file_name, topic_name, 0).back();

  // Initialize map util
  std::shared_ptr<MPL::VoxelMapUtil> map_util(new MPL::VoxelMapUtil);
  setMap(map_util, map);

  // Free unknown space and dilate obstacles
  map_util->freeUnknown();
  // Inflate obstacle using robot radius (>0)
  double robot_r = 0.0;
  if (robot_r > 0) {
    vec_Vec3i ns;
    int rn = std::ceil(robot_r / map_util->getRes());
    for (int nx = -rn; nx <= rn; nx++) {
      for (int ny = -rn; ny <= rn; ny++) {
        if (nx == 0 && ny == 0) continue;
        if (std::hypot(nx, ny) > rn) continue;
        ns.push_back(Vec3i(nx, ny, 0));
      }
    }
    map_util->dilate(ns);
  }

  // Publish the dilated map for visualization
  getMap(map_util, map);
  map.header = header;
  map_pub->publish(map);

  // Initialize planner
  double dt = node->declare_parameter("dt", 1.0);
  double v_max = node->declare_parameter("v_max", 2.0);
  double a_max = node->declare_parameter("a_max", 1.0);
  double yaw_max = node->declare_parameter("yaw_max", -1.0);
  double u = node->declare_parameter("u", 1.0);
  double u_yaw = node->declare_parameter("u_yaw", 0.3);
  int num = node->declare_parameter("num", 1);
  bool use_3d = node->declare_parameter("use_3d", false);
  bool use_yaw = node->declare_parameter("use_yaw", false);

  // Set control input
  vec_E<VecDf> U;
  const decimal_t du = u / num;
  if (use_3d && !use_yaw) {
    for (decimal_t dx = -u; dx <= u; dx += du)
      for (decimal_t dy = -u; dy <= u; dy += du)
        for (decimal_t dz = -u; dz <= u; dz += du)
          U.push_back(Vec3f(dx, dy, dz));
  } else if (!use_3d && !use_yaw) {
    for (decimal_t dx = -u; dx <= u; dx += du)
      for (decimal_t dy = -u; dy <= u; dy += du) U.push_back(Vec3f(dx, dy, 0));
  } else if (!use_3d && use_yaw) {
    for (decimal_t dx = -u; dx <= u; dx += du)
      for (decimal_t dy = -u; dy <= u; dy += du)
        for (decimal_t dyaw = -u_yaw; dyaw <= u_yaw; dyaw += u_yaw) {
          Vec4f vec;
          vec << dx, dy, 0, dyaw;
          U.push_back(vec);
        }
  } else if (use_3d && use_yaw) {
    for (decimal_t dx = -u; dx <= u; dx += du)
      for (decimal_t dy = -u; dy <= u; dy += du)
        for (decimal_t dz = -u; dz <= u; dz += du)
          for (decimal_t dyaw = -u_yaw; dyaw <= u_yaw; dyaw += u_yaw) {
            Vec4f vec;
            vec << dx, dy, dz, dyaw;
            U.push_back(vec);
          }
  }

  // Set start and goal
  double start_x = node->declare_parameter("start_x", 12.5);
  double start_y = node->declare_parameter("start_y", 1.4);
  double start_z = node->declare_parameter("start_z", 0.0);
  double start_vx = node->declare_parameter("start_vx", 0.0);
  double start_vy = node->declare_parameter("start_vy", 0.0);
  double start_vz = node->declare_parameter("start_vz", 0.0);
  double goal_x = node->declare_parameter("goal_x", 6.4);
  double goal_y = node->declare_parameter("goal_y", 16.6);
  double goal_z = node->declare_parameter("goal_z", 0.0);

  Waypoint3D start;
  start.pos = Vec3f(start_x, start_y, start_z);
  start.vel = Vec3f(start_vx, start_vy, start_vz);
  start.acc = Vec3f(0, 0, 0);
  start.jrk = Vec3f(0, 0, 0);
  start.yaw = 0;
  start.use_pos = true;
  start.use_vel = true;
  start.use_acc = false;
  start.use_jrk = false;
  start.use_yaw = use_yaw;

  Waypoint3D goal(start.control);
  goal.pos = Vec3f(goal_x, goal_y, goal_z);
  goal.vel = Vec3f(0, 0, 0);
  goal.acc = Vec3f(0, 0, 0);
  goal.jrk = Vec3f(0, 0, 0);

  std::unique_ptr<MPL::VoxelMapPlanner> planner_ptr;

  planner_ptr.reset(new MPL::VoxelMapPlanner(true));
  planner_ptr->setMapUtil(map_util);
  planner_ptr->setVmax(v_max);
  planner_ptr->setAmax(a_max);
  planner_ptr->setYawmax(yaw_max);
  planner_ptr->setDt(dt);
  planner_ptr->setU(U);
  planner_ptr->setTol(0.5);

  // Planning thread!
  auto t0 = node->get_clock()->now();
  bool valid = planner_ptr->plan(start, goal);

  if (!valid) {
    RCLCPP_WARN(node->get_logger(),
                "Failed! Takes %f sec for planning, expand [%zu] nodes",
                (node->get_clock()->now() - t0).seconds(),
                planner_ptr->getCloseSet().size());
  } else {
    RCLCPP_INFO(node->get_logger(),
                "Succeed! Takes %f sec for planning, expand [%zu] nodes",
                (node->get_clock()->now() - t0).seconds(),
                planner_ptr->getCloseSet().size());

    auto traj = planner_ptr->getTraj();
    // Publish trajectory as primitives
    planning_ros_msgs::msg::PrimitiveArray prs_msg =
        toPrimitiveArrayROSMsg(traj.getPrimitives());
    prs_msg.header = header;
    prs_pub->publish(prs_msg);

    // Publish trajectory
    planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
    traj_msg.header = header;
    traj_pub->publish(traj_msg);

    printf(
        "Raw traj -- J(VEL): %f, J(ACC): %f, J(JRK): %f, J(SNP): %f, J(YAW): "
        "%f, total time: %f\n",
        traj.J(Control::VEL), traj.J(Control::ACC), traj.J(Control::JRK),
        traj.J(Control::SNP), traj.Jyaw(), traj.getTotalTime());

    // Get intermediate waypoints
    auto waypoints = traj.getWaypoints();
    for (size_t i = 1; i < waypoints.size() - 1; i++)
      waypoints[i].control = Control::VEL;
    auto dts = traj.getSegmentTimes();

    // Generate higher order polynomials
    TrajSolver3D traj_solver(Control::JRK);
    traj_solver.setWaypoints(waypoints);
    traj_solver.setDts(dts);
    traj = traj_solver.solve();

    // Publish refined trajectory
    planning_ros_msgs::msg::Trajectory refined_traj_msg = toTrajectoryROSMsg(traj);
    refined_traj_msg.header = header;
    refined_traj_pub->publish(refined_traj_msg);

    printf(
        "Refined traj -- J(VEL): %f, J(ACC): %f, J(JRK): %f, J(SNP): %f, "
        "J(YAW): %f, total time: %f\n",
        traj.J(Control::VEL), traj.J(Control::ACC), traj.J(Control::JRK),
        traj.J(Control::SNP), traj.Jyaw(), traj.getTotalTime());
  }

  // Publish expanded nodes
  auto ps = vec_to_cloud(planner_ptr->getCloseSet());
  ps.header = header;
  cloud_pub->publish(ps);

  // Publish location of start and goal
  vec_Vec3f sg_pts;
  sg_pts.push_back(Vec3f(start_x, start_y, start_z));
  sg_pts.push_back(Vec3f(goal_x, goal_y, goal_z));
  auto sg_cloud = vec_to_cloud(sg_pts);
  sg_cloud.header = header;
  sg_pub->publish(sg_cloud);

  rclcpp::spin(node);

  return 0;
}
