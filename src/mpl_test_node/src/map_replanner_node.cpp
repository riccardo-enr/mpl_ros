#include <mpl_planner/planner/map_planner.h>
#include <planning_ros_msgs/msg/voxel_map.hpp>
#include <planning_ros_utils/data_ros_utils.h>
#include <planning_ros_utils/primitive_ros_utils.h>
#include <planning_ros_utils/voxel_grid.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int8.hpp>

#include "bag_reader.hpp"

using namespace MPL;

static rclcpp::Node::SharedPtr g_node;

static VoxelMapPlanner planner_(true);
static VoxelMapPlanner replan_planner_(true);

static std::unique_ptr<VoxelGrid> voxel_mapper_;

static std::shared_ptr<VoxelMapUtil> map_util;

static rclcpp::Publisher<planning_ros_msgs::msg::VoxelMap>::SharedPtr map_pub;
static rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr sg_pub;
static rclcpp::Publisher<planning_ros_msgs::msg::PrimitiveArray>::SharedPtr changed_prs_pub;
static std::vector<rclcpp::Publisher<planning_ros_msgs::msg::PrimitiveArray>::SharedPtr> prs_pub;
static std::vector<rclcpp::Publisher<planning_ros_msgs::msg::Trajectory>::SharedPtr> traj_pub;
static std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> linked_cloud_pub;
static std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> close_cloud_pub;
static std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> open_cloud_pub;
static std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> expanded_cloud_pub;

static std_msgs::msg::Header header;

static Waypoint3D start, goal;
static bool terminated = false;

void setMap(std::shared_ptr<VoxelMapUtil> &map_util,
            const planning_ros_msgs::msg::VoxelMap &msg) {
  Vec3f ori(msg.origin.x, msg.origin.y, msg.origin.z);
  Vec3i dim(msg.dim.x, msg.dim.y, msg.dim.z);
  decimal_t res = msg.resolution;
  std::vector<signed char> map = msg.data;

  map_util->setMap(ori, dim, map, res);
}

void getMap(std::shared_ptr<VoxelMapUtil> &map_util,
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

void visualizeGraph(int id, const VoxelMapPlanner &planner) {
  if (id < 0 || id > 1) return;

  // Publish location of start and goal
  vec_Vec3f sg_pts;
  sg_pts.push_back(start.pos);
  sg_pts.push_back(goal.pos);
  auto sg_cloud = vec_to_cloud(sg_pts);
  sg_cloud.header = header;
  sg_pub->publish(sg_cloud);

  // Publish expanded nodes
  auto expanded_ps = vec_to_cloud(planner.getExpandedNodes());
  expanded_ps.header = header;
  expanded_cloud_pub[id]->publish(expanded_ps);

  // Publish nodes in closed set
  auto close_ps = vec_to_cloud(planner.getCloseSet());
  close_ps.header = header;
  close_cloud_pub[id]->publish(close_ps);

  // Publish nodes in open set
  auto open_ps = vec_to_cloud(planner.getOpenSet());
  open_ps.header = header;
  open_cloud_pub[id]->publish(open_ps);

  // Publish linked nodes
  auto linked_ps = vec_to_cloud(planner.getLinkedNodes());
  linked_ps.header = header;
  linked_cloud_pub[id]->publish(linked_ps);

  // Publish primitives
  planning_ros_msgs::msg::PrimitiveArray prs_msg =
      toPrimitiveArrayROSMsg(planner.getExpandedEdges());
  prs_msg.header = header;
  prs_pub[id]->publish(prs_msg);
}

void replanCallback(const std_msgs::msg::Bool::SharedPtr /*msg*/) {
  if (terminated) return;
  auto t0 = g_node->get_clock()->now();
  bool valid = planner_.plan(start, goal);
  if (!valid) {
    RCLCPP_ERROR(g_node->get_logger(),
                 "Failed! Takes %f sec for planning, expand [%zu] nodes",
                 (g_node->get_clock()->now() - t0).seconds(),
                 planner_.getCloseSet().size());
    terminated = true;
  } else {
    RCLCPP_WARN(g_node->get_logger(),
                "Succeed! Takes %f sec for normal planning, openset: [%zu], "
                "closeset (expanded): [%zu](%zu), total: [%zu]",
                (g_node->get_clock()->now() - t0).seconds(),
                planner_.getOpenSet().size(),
                planner_.getCloseSet().size(),
                planner_.getExpandedNodes().size(),
                planner_.getOpenSet().size() + planner_.getCloseSet().size());

    auto traj = planner_.getTraj();
    planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
    traj_msg.header = header;
    for (auto &it : traj_msg.primitives) {
      it.cz[5] += 0.2;
    }
    traj_pub[0]->publish(traj_msg);

    printf(
        "================== Traj -- J(VEL): %f, J(ACC): %f, J(JRK): %f, total "
        "time: %f\n",
        traj.J(Control::VEL), traj.J(Control::ACC), traj.J(Control::JRK),
        traj.getTotalTime());
  }
  visualizeGraph(0, planner_);

  auto t1 = g_node->get_clock()->now();
  valid = replan_planner_.plan(start, goal);
  if (!valid) {
    RCLCPP_ERROR(g_node->get_logger(),
                 "Failed! Takes %f sec for planning, expand [%zu] nodes",
                 (g_node->get_clock()->now() - t1).seconds(),
                 replan_planner_.getCloseSet().size());
    terminated = true;
  } else {
    RCLCPP_WARN(g_node->get_logger(),
                "Succeed! Takes %f sec for lpastar planning, openset: [%zu], "
                "closeset (expanded): [%zu](%zu), total: [%zu]",
                (g_node->get_clock()->now() - t1).seconds(),
                replan_planner_.getOpenSet().size(),
                replan_planner_.getCloseSet().size(),
                replan_planner_.getExpandedNodes().size(),
                replan_planner_.getOpenSet().size() +
                    replan_planner_.getCloseSet().size());

    auto traj = replan_planner_.getTraj();
    planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
    traj_msg.header = header;
    for (auto &it : traj_msg.primitives) {
      it.cz[5] += 0.2;
    }
    traj_pub[1]->publish(traj_msg);

    printf(
        "================== Traj -- J(VEL): %f, J(ACC): %f, J(JRK): %f, total "
        "time: %f\n",
        traj.J(Control::VEL), traj.J(Control::ACC), traj.J(Control::JRK),
        traj.getTotalTime());
  }
  visualizeGraph(1, replan_planner_);
}

void clearCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  vec_Vec3f pts = cloud_to_vec(*msg);
  vec_Vec3i pns = map_util->rayTrace(pts.front(), pts.back());
  vec_Vec3i new_clear;
  for (const auto &pn : pns) {
    if (map_util->isOccupied(pn)) {
      voxel_mapper_->clear(pn(0), pn(1));
      new_clear.push_back(pn);
    }
  }

  planning_ros_msgs::msg::VoxelMap map = voxel_mapper_->getMap();

  setMap(map_util, map);

  getMap(map_util, map);
  map.header = header;
  map_pub->publish(map);

  if (replan_planner_.initialized()) {
    replan_planner_.updateClearedNodes(new_clear);
  }
}

void addCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  vec_Vec3f pts = cloud_to_vec(*msg);
  vec_Vec3i pns = map_util->rayTrace(pts.front(), pts.back());

  vec_Vec3i ns;
  for (int nx = -2; nx <= 2; nx++)
    for (int ny = -2; ny <= 2; ny++) ns.push_back(Vec3i(nx, ny, 0));
  vec_Vec3i new_obs;
  for (const auto &it : pns) {
    for (const auto &itt : ns) {
      auto pn = it + itt;
      if (map_util->isFree(pn)) {
        voxel_mapper_->fill(pn(0), pn(1));
        new_obs.push_back(pn);
      }
    }
  }

  planning_ros_msgs::msg::VoxelMap map = voxel_mapper_->getMap();

  setMap(map_util, map);
  getMap(map_util, map);
  map.header = header;
  map_pub->publish(map);

  if (replan_planner_.initialized()) {
    replan_planner_.updateBlockedNodes(new_obs);
  }
}

void subtreeCallback(const std_msgs::msg::Int8::SharedPtr msg) {
  if (replan_planner_.initialized())
    replan_planner_.getSubStateSpace(msg->data);
  else
    return;
  auto ws = replan_planner_.getTraj().getWaypoints();
  if (ws.size() < 3)
    terminated = true;
  else
    start = ws[1];

  visualizeGraph(1, replan_planner_);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("map_replanner_node");

  auto subtree_sub = g_node->create_subscription<std_msgs::msg::Int8>(
      "~/subtree", 1, subtreeCallback);
  auto replan_sub = g_node->create_subscription<std_msgs::msg::Bool>(
      "~/replan", 1, replanCallback);
  auto add_cloud_sub = g_node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "~/add_cloud", 1, addCloudCallback);
  auto clear_cloud_sub = g_node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "~/clear_cloud", 1, clearCloudCallback);
  map_pub = g_node->create_publisher<planning_ros_msgs::msg::VoxelMap>(
      "~/voxel_map", rclcpp::QoS(1).transient_local());
  sg_pub = g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/start_and_goal", rclcpp::QoS(1).transient_local());

  prs_pub.push_back(g_node->create_publisher<planning_ros_msgs::msg::PrimitiveArray>(
      "~/primitives0", rclcpp::QoS(1).transient_local()));
  prs_pub.push_back(g_node->create_publisher<planning_ros_msgs::msg::PrimitiveArray>(
      "~/primitives1", rclcpp::QoS(1).transient_local()));

  changed_prs_pub = g_node->create_publisher<planning_ros_msgs::msg::PrimitiveArray>(
      "~/changed_primitives", rclcpp::QoS(1).transient_local());

  traj_pub.push_back(g_node->create_publisher<planning_ros_msgs::msg::Trajectory>(
      "~/trajectory0", rclcpp::QoS(1).transient_local()));
  traj_pub.push_back(g_node->create_publisher<planning_ros_msgs::msg::Trajectory>(
      "~/trajectory1", rclcpp::QoS(1).transient_local()));

  close_cloud_pub.push_back(g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/close_cloud0", rclcpp::QoS(1).transient_local()));
  close_cloud_pub.push_back(g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/close_cloud1", rclcpp::QoS(1).transient_local()));

  open_cloud_pub.push_back(g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/open_set0", rclcpp::QoS(1).transient_local()));
  open_cloud_pub.push_back(g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/open_set1", rclcpp::QoS(1).transient_local()));

  linked_cloud_pub.push_back(g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/linked_pts0", rclcpp::QoS(1).transient_local()));
  linked_cloud_pub.push_back(g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/linked_pts1", rclcpp::QoS(1).transient_local()));

  expanded_cloud_pub.push_back(g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/expanded_cloud0", rclcpp::QoS(1).transient_local()));
  expanded_cloud_pub.push_back(g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/expanded_cloud1", rclcpp::QoS(1).transient_local()));

  header.frame_id = std::string("map");
  // Read map from bag file
  std::string file_name = g_node->declare_parameter("file", std::string("voxel_map"));
  std::string map_name = g_node->declare_parameter("map_name", std::string("voxel_map"));
  std::string cloud_name = g_node->declare_parameter("cloud_name", std::string("cloud"));

  auto cloud =
      read_bag<sensor_msgs::msg::PointCloud2>(file_name, cloud_name, 0).back();
  planning_ros_msgs::msg::VoxelMap map =
      read_bag<planning_ros_msgs::msg::VoxelMap>(file_name, map_name, 0).back();

  double res = map.resolution;
  Vec3f origin(map.origin.x, map.origin.y, map.origin.z);
  Vec3f dim_v(map.dim.x * res, map.dim.y * res, map.dim.z * res);

  voxel_mapper_.reset(new VoxelGrid(origin, dim_v, res));
  voxel_mapper_->addCloud(cloud_to_vec(cloud));
  map = voxel_mapper_->getMap();

  // Initialize map util
  map_util.reset(new VoxelMapUtil);
  setMap(map_util, map);

  map_util->freeUnknown();

  getMap(map_util, map);
  map.header = header;
  map_pub->publish(map);

  bool replan = g_node->declare_parameter("replan", false);
  (void)replan;

  // Set start and goal
  double start_x = g_node->declare_parameter("start_x", 12.5);
  double start_y = g_node->declare_parameter("start_y", 1.4);
  double start_z = g_node->declare_parameter("start_z", 0.0);
  double start_vx = g_node->declare_parameter("start_vx", 0.0);
  double start_vy = g_node->declare_parameter("start_vy", 0.0);
  double start_vz = g_node->declare_parameter("start_vz", 0.0);
  double start_ax = g_node->declare_parameter("start_ax", 0.0);
  double start_ay = g_node->declare_parameter("start_ay", 0.0);
  double start_az = g_node->declare_parameter("start_az", 0.0);
  double goal_x = g_node->declare_parameter("goal_x", 6.4);
  double goal_y = g_node->declare_parameter("goal_y", 16.6);
  double goal_z = g_node->declare_parameter("goal_z", 0.0);

  start.pos = Vec3f(start_x, start_y, start_z);
  start.vel = Vec3f(start_vx, start_vy, start_vz);
  start.acc = Vec3f(start_ax, start_ay, start_az);
  start.jrk = Vec3f::Zero();
  start.use_pos = true;
  start.use_vel = true;
  start.use_acc = false;
  start.use_jrk = false;
  start.use_yaw = false;

  goal.pos = Vec3f(goal_x, goal_y, goal_z);
  goal.vel = Vec3f(0, 0, 0);
  goal.acc = Vec3f(0, 0, 0);
  goal.jrk = Vec3f(0, 0, 0);
  goal.control = start.control;

  // Initialize planner
  double dt = g_node->declare_parameter("dt", 1.0);
  int ndt = g_node->declare_parameter("ndt", -1);
  double v_max = g_node->declare_parameter("v_max", 2.0);
  double a_max = g_node->declare_parameter("a_max", 1.0);
  double j_max = g_node->declare_parameter("j_max", 1.0);
  double u_max = g_node->declare_parameter("u_max", 1.0);
  int max_num = g_node->declare_parameter("max_num", -1);
  int num = g_node->declare_parameter("num", 1);
  bool use_3d = g_node->declare_parameter("use_3d", false);
  (void)ndt;

  vec_E<VecDf> U;
  const decimal_t du = u_max / num;
  if (use_3d) {
    decimal_t du_z = u_max / num;
    for (decimal_t dx = -u_max; dx <= u_max; dx += du)
      for (decimal_t dy = -u_max; dy <= u_max; dy += du)
        for (decimal_t dz = -u_max; dz <= u_max; dz += du_z)
          U.push_back(Vec3f(dx, dy, dz));
  } else {
    for (decimal_t dx = -u_max; dx <= u_max; dx += du)
      for (decimal_t dy = -u_max; dy <= u_max; dy += du)
        U.push_back(Vec3f(dx, dy, 0));
  }

  planner_.setMapUtil(map_util);
  planner_.setEpsilon(1.0);
  planner_.setVmax(v_max);
  planner_.setAmax(a_max);
  planner_.setJmax(j_max);
  planner_.setDt(dt);
  planner_.setMaxNum(max_num);
  planner_.setU(U);
  planner_.setTol(0.5, 1, 1);
  planner_.setLPAstar(false);

  replan_planner_.setMapUtil(map_util);
  replan_planner_.setEpsilon(1.0);
  replan_planner_.setVmax(v_max);
  replan_planner_.setAmax(a_max);
  replan_planner_.setJmax(j_max);
  replan_planner_.setDt(dt);
  replan_planner_.setMaxNum(-1);
  replan_planner_.setU(U);
  replan_planner_.setTol(0.5, 1, 1);
  replan_planner_.setLPAstar(true);

  // Initial planning
  auto init = std::make_shared<std_msgs::msg::Bool>();
  replanCallback(init);

  rclcpp::spin(g_node);

  return 0;
}
