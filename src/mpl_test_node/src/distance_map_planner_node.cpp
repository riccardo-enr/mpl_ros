#include <planning_ros_msgs/msg/voxel_map.hpp>
#include <planning_ros_utils/data_ros_utils.h>
#include <rclcpp/rclcpp.hpp>

#include "bag_reader.hpp"

#include <mpl_planner/planner/map_planner.h>
#include <mpl_traj_solver/traj_solver.h>
#include <planning_ros_utils/primitive_ros_utils.h>

planning_ros_msgs::msg::VoxelMap sliceMap(const planning_ros_msgs::msg::VoxelMap &map,
                                          double h, double hh = 0) {
  double res = map.resolution;
  int hhi = hh / res;
  int h_min = (h - map.origin.z) / res - hhi;
  h_min = h_min >= 0 ? h_min : 0;
  h_min = h_min < map.dim.z ? h_min : map.dim.z - 1;
  int h_max = (h - map.origin.z) / res + hhi + 1;
  h_max = h_max > 0 ? h_max : 1;
  h_max = h_max <= map.dim.z ? h_max : map.dim.z;

  planning_ros_msgs::msg::VoxelMap voxel_map;
  voxel_map.origin.x = map.origin.x;
  voxel_map.origin.y = map.origin.y;
  voxel_map.origin.z = h;
  voxel_map.dim.x = map.dim.x;
  voxel_map.dim.y = map.dim.y;
  voxel_map.dim.z = 1;
  voxel_map.resolution = map.resolution;

  voxel_map.data.resize(map.dim.x * map.dim.y, -1);

  for (int nx = 0; nx < map.dim.x; nx++) {
    for (int ny = 0; ny < map.dim.y; ny++) {
      for (int hi = h_min; hi < h_max; hi++) {
        int map_idx = nx + map.dim.x * ny + map.dim.x * map.dim.y * hi;
        int idx = nx + map.dim.x * ny;
        voxel_map.data[idx] = std::max(voxel_map.data[idx], map.data[map_idx]);
      }
    }
  }

  return voxel_map;
}

void setMap(std::shared_ptr<MPL::OccMapUtil> &map_util,
            const planning_ros_msgs::msg::VoxelMap &msg) {
  Vec2f ori(msg.origin.x, msg.origin.y);
  Vec2i dim(msg.dim.x, msg.dim.y);
  decimal_t res = msg.resolution;
  std::vector<signed char> map = msg.data;

  map_util->setMap(ori, dim, map, res);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("distance_map_planner_node");

  auto map_pub =
      node->create_publisher<planning_ros_msgs::msg::VoxelMap>("~/voxel_map", rclcpp::QoS(1).transient_local());
  auto region_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("~/region", rclcpp::QoS(1).transient_local());
  auto sg_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("~/sg", rclcpp::QoS(1).transient_local());
  auto cloud_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("~/cloud", rclcpp::QoS(1).transient_local());
  auto raw_traj_pub =
      node->create_publisher<planning_ros_msgs::msg::Trajectory>("~/raw", rclcpp::QoS(1).transient_local());
  auto perturb_traj_pub =
      node->create_publisher<planning_ros_msgs::msg::Trajectory>("~/perturb", rclcpp::QoS(1).transient_local());
  auto global_traj_pub =
      node->create_publisher<planning_ros_msgs::msg::Trajectory>("~/global", rclcpp::QoS(1).transient_local());

  // Read map from bag file
  std::string file_name = node->declare_parameter("file", std::string("voxel_map"));
  std::string topic_name = node->declare_parameter("topic", std::string("voxel_map"));

  double h = node->declare_parameter("height", 0.8);

  planning_ros_msgs::msg::VoxelMap map =
      read_bag<planning_ros_msgs::msg::VoxelMap>(file_name, topic_name, 0).back();
  map = sliceMap(map, h, 2.0);
  map.header.frame_id = "map";
  map_pub->publish(map);

  // Set start and goal
  double start_x = node->declare_parameter("start_x", 12.5);
  double start_y = node->declare_parameter("start_y", 1.4);
  double start_vx = node->declare_parameter("start_vx", 0.0);
  double start_vy = node->declare_parameter("start_vy", 0.0);
  double goal_x = node->declare_parameter("goal_x", 6.4);
  double goal_y = node->declare_parameter("goal_y", 16.6);

  Waypoint2D start;
  start.pos = Vec2f(start_x, start_y);
  start.vel = Vec2f(start_vx, start_vy);
  start.acc = Vec2f(0, 0);
  start.jrk = Vec2f(0, 0);
  start.yaw = 0;
  start.use_pos = true;
  start.use_vel = true;
  start.use_acc = false;
  start.use_jrk = false;
  start.use_yaw = false;

  Waypoint2D goal(start.control);
  goal.pos = Vec2f(goal_x, goal_y);
  goal.vel = Vec2f(0, 0);
  goal.acc = Vec2f(0, 0);
  goal.jrk = Vec2f(0, 0);

  std::shared_ptr<MPL::OccMapUtil> map_util =
      std::make_shared<MPL::OccMapUtil>();
  setMap(map_util, map);
  map_util->freeUnknown();

  // Initialize planner
  double dt = node->declare_parameter("dt", 1.0);
  int ndt = node->declare_parameter("ndt", -1);
  double v_max = node->declare_parameter("v_max", 2.0);
  double a_max = node->declare_parameter("a_max", 1.0);
  double u = node->declare_parameter("u", 1.0);
  double u_yaw = node->declare_parameter("u_yaw", 0.5);
  int num = node->declare_parameter("num", 1);
  double potential_weight = node->declare_parameter("potential_weight", 1.0);
  (void)ndt;
  (void)u_yaw;
  (void)potential_weight;

  vec_E<VecDf> U;
  const decimal_t du = u / num;
  for (decimal_t dx = -u; dx <= u; dx += du)
    for (decimal_t dy = -u; dy <= u; dy += du) U.push_back(Vec2f(dx, dy));

  std::unique_ptr<MPL::OccMapPlanner> planner_ptr;

  planner_ptr.reset(new MPL::OccMapPlanner(true));
  planner_ptr->setMapUtil(map_util);
  planner_ptr->setVmax(v_max);
  planner_ptr->setAmax(a_max);
  planner_ptr->setEpsilon(1.0);
  planner_ptr->setDt(dt);
  planner_ptr->setU(U);
  planner_ptr->setTol(0.2);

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

    const auto traj = planner_ptr->getTraj();
    planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
    traj_msg.header.frame_id = "map";
    raw_traj_pub->publish(traj_msg);

    // Create a path from planned traj
    const auto ws = traj.getWaypoints();
    vec_Vec2f path;
    for (const auto &w : ws) path.push_back(w.pos);

    planner_ptr.reset(new MPL::OccMapPlanner(false));
    planner_ptr->setMapUtil(map_util);
    planner_ptr->setVmax(v_max);
    planner_ptr->setAmax(a_max);
    planner_ptr->setEpsilon(1.0);
    planner_ptr->setDt(dt);
    planner_ptr->setU(U);
    planner_ptr->setTol(0.5);

    planner_ptr->setSearchRadius(Vec2f(0.5, 0.5));
    planner_ptr->setSearchRegion(path);
    planner_ptr->setPotentialRadius(Vec2f(1.5, 1.5));
    planner_ptr->setPotentialWeight(10);
    planner_ptr->setGradientWeight(0);
    planner_ptr->updatePotentialMap(start.pos);

    planner_ptr->plan(start, goal);
    planning_ros_msgs::msg::Trajectory perturb_traj_msg =
        toTrajectoryROSMsg(planner_ptr->getTraj(), 1);
    perturb_traj_msg.header.frame_id = "map";
    perturb_traj_pub->publish(perturb_traj_msg);

    auto region_msg = vec_to_cloud(planner_ptr->getSearchRegion(), -2);
    region_msg.header.frame_id = "map";
    region_pub->publish(region_msg);

    std::shared_ptr<MPL::OccMapUtil> global_map_util =
        std::make_shared<MPL::OccMapUtil>();
    setMap(global_map_util, map);
    global_map_util->freeUnknown();

    planner_ptr.reset(new MPL::OccMapPlanner(false));
    planner_ptr->setMapUtil(global_map_util);
    planner_ptr->setVmax(v_max);
    planner_ptr->setAmax(a_max);
    planner_ptr->setEpsilon(1.0);
    planner_ptr->setDt(dt);
    planner_ptr->setU(U);
    planner_ptr->setTol(0.5);

    planner_ptr->setPotentialRadius(Vec2f(1.5, 1.5));
    planner_ptr->setPotentialWeight(10);
    planner_ptr->setGradientWeight(0);
    planner_ptr->updatePotentialMap(start.pos);

    planner_ptr->plan(start, goal);
    planning_ros_msgs::msg::Trajectory global_traj_msg =
        toTrajectoryROSMsg(planner_ptr->getTraj());
    global_traj_msg.header.frame_id = "map";
    global_traj_pub->publish(global_traj_msg);
  }

  auto potential = planner_ptr->getPotentialCloud();
  for (auto &it : potential) it(2) -= 1;
  auto cloud_msg = vec_to_cloud(potential);
  cloud_msg.header.frame_id = "map";
  cloud_pub->publish(cloud_msg);

  vec_Vec2f sg;
  sg.push_back(start.pos);
  sg.push_back(goal.pos);
  auto sg_msg = vec_to_cloud(sg, 1);
  sg_msg.header.frame_id = "map";
  sg_pub->publish(sg_msg);

  rclcpp::spin(node);

  return 0;
}
