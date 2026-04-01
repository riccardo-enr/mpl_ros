#include <decomp_ros_utils/data_ros_utils.h>
#include <mpl_external_planner/ellipsoid_planner/ellipsoid_planner.h>
#include <planning_ros_utils/data_ros_utils.h>
#include <planning_ros_utils/primitive_ros_utils.h>
#include <rclcpp/rclcpp.hpp>

#include "bag_reader.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ellipsoid_planner_node");

  auto es_pub =
      node->create_publisher<decomp_ros_msgs::msg::EllipsoidArray>("~/ellipsoids", rclcpp::QoS(1).transient_local());
  auto sg_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("~/start_and_goal", rclcpp::QoS(1).transient_local());
  auto traj_pub =
      node->create_publisher<planning_ros_msgs::msg::Trajectory>("~/trajectory", rclcpp::QoS(1).transient_local());
  auto prior_traj_pub =
      node->create_publisher<planning_ros_msgs::msg::Trajectory>("~/prior_trajectory", rclcpp::QoS(1).transient_local());
  auto cloud_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("~/cloud", rclcpp::QoS(1).transient_local());
  auto ps_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("~/ps", rclcpp::QoS(1).transient_local());

  auto t0 = node->get_clock()->now();
  // Read map from bag file
  std::string file_name = node->declare_parameter("file", std::string("voxel_map"));
  std::string topic_name = node->declare_parameter("topic", std::string("voxel_map"));
  auto map_cloud =
      read_bag<sensor_msgs::msg::PointCloud2>(file_name, topic_name, 0).back();
  cloud_pub->publish(map_cloud);

  double robot_radius = node->declare_parameter("robot_r", 0.5);
  Vec3f origin, dim;
  origin(0) = node->declare_parameter("origin_x", 0.0);
  origin(1) = node->declare_parameter("origin_y", 0.0);
  origin(2) = node->declare_parameter("origin_z", 0.0);
  dim(0) = node->declare_parameter("range_x", 0.0);
  dim(1) = node->declare_parameter("range_y", 0.0);
  dim(2) = node->declare_parameter("range_z", 0.0);

  RCLCPP_INFO(node->get_logger(), "Takes %f sec to set up map!",
              (node->get_clock()->now() - t0).seconds());
  t0 = node->get_clock()->now();

  // Initialize planner
  double dt = node->declare_parameter("dt", 1.0);
  double epsilon = node->declare_parameter("epsilon", 1.0);
  double v_max = node->declare_parameter("v_max", -1.0);
  double a_max = node->declare_parameter("a_max", -1.0);
  double u_max = node->declare_parameter("u_max", 1.0);
  double u_max_z = node->declare_parameter("u_max_z", 1.0);
  double w = node->declare_parameter("w", 10.0);
  int num = node->declare_parameter("num", 1);
  int max_num = node->declare_parameter("max_num", -1);
  bool use_3d = node->declare_parameter("use_3d", false);

  std::unique_ptr<MPL::EllipsoidPlanner> planner_;
  planner_.reset(new MPL::EllipsoidPlanner(true));
  planner_->setMap(cloud_to_vec(map_cloud), robot_radius, origin, dim);
  planner_->setEpsilon(epsilon);
  planner_->setVmax(v_max);
  planner_->setAmax(a_max);
  planner_->setDt(dt);
  planner_->setW(w);
  planner_->setMaxNum(max_num);
  planner_->setTol(2.0, 2.0, 100.0);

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

  bool use_acc = node->declare_parameter("use_acc", true);
  bool use_jrk = node->declare_parameter("use_jrk", true);

  Waypoint3D start;
  start.pos = Vec3f(start_x, start_y, start_z);
  start.vel = Vec3f(start_vx, start_vy, start_vz);
  start.acc = Vec3f(0, 0, 0);
  start.jrk = Vec3f(0, 0, 0);
  start.use_pos = true;
  start.use_vel = true;
  start.use_acc = use_acc;
  start.use_jrk = use_jrk;
  start.use_yaw = false;

  Waypoint3D goal(start.control);
  goal.pos = Vec3f(goal_x, goal_y, goal_z);
  goal.vel = Vec3f(0, 0, 0);
  goal.acc = Vec3f(0, 0, 0);
  goal.jrk = Vec3f(0, 0, 0);

  // Publish location of start and goal
  vec_Vec3f sg_pts;
  sg_pts.push_back(Vec3f(start_x, start_y, start_z));
  sg_pts.push_back(Vec3f(goal_x, goal_y, goal_z));
  auto sg_cloud = vec_to_cloud(sg_pts);
  sg_cloud.header.frame_id = "map";
  sg_pub->publish(sg_cloud);

  // Read prior traj
  std::string traj_file_name = node->declare_parameter("traj_file", std::string(""));
  std::string traj_topic_name = node->declare_parameter("traj_topic", std::string(""));
  bool use_prior = node->declare_parameter("use_prior", false);
  if (!traj_file_name.empty()) {
    planning_ros_msgs::msg::Trajectory prior_traj =
        read_bag<planning_ros_msgs::msg::Trajectory>(traj_file_name, traj_topic_name, 0)
            .back();
    if (!prior_traj.primitives.empty()) {
      prior_traj_pub->publish(prior_traj);
      if (use_prior) {
        planner_->setPriorTrajectory(toTrajectory3D(prior_traj));
        goal.use_acc = false;
        goal.use_jrk = false;
      }
    }
  }

  // Set input control
  vec_E<VecDf> U;
  const decimal_t du = u_max / num;
  if (use_3d) {
    decimal_t du_z = u_max_z / num;
    for (decimal_t dx = -u_max; dx <= u_max; dx += du)
      for (decimal_t dy = -u_max; dy <= u_max; dy += du)
        for (decimal_t dz = -u_max_z; dz <= u_max_z; dz += du_z)
          U.push_back(Vec3f(dx, dy, dz));
  } else {
    for (decimal_t dx = -u_max; dx <= u_max; dx += du)
      for (decimal_t dy = -u_max; dy <= u_max; dy += du)
        U.push_back(Vec3f(dx, dy, 0));
  }
  planner_->setU(U);

  t0 = node->get_clock()->now();
  bool valid = planner_->plan(start, goal);

  // Publish expanded nodes
  auto ps = vec_to_cloud(planner_->getCloseSet());
  ps.header.frame_id = "map";
  ps_pub->publish(ps);

  if (!valid) {
    RCLCPP_WARN(node->get_logger(),
                "Failed! Takes %f sec for planning, expand [%zu] nodes",
                (node->get_clock()->now() - t0).seconds(),
                planner_->getCloseSet().size());
  } else {
    RCLCPP_INFO(node->get_logger(),
                "Succeed! Takes %f sec for planning, expand [%zu] nodes",
                (node->get_clock()->now() - t0).seconds(),
                planner_->getCloseSet().size());

    auto traj = planner_->getTraj();
    planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
    traj_msg.header.frame_id = "map";
    traj_pub->publish(traj_msg);

    printf(
        "================== Traj -- total J(VEL): %f, J(ACC): %F, J(JRK): %f, "
        "total time: %f\n",
        traj.J(Control::VEL), traj.J(Control::ACC), traj.J(Control::SNP),
        traj.getTotalTime());

    vec_E<Ellipsoid3D> Es =
        sample_ellipsoids(traj, Vec3f(robot_radius, robot_radius, 0.1), 50);
    decomp_ros_msgs::msg::EllipsoidArray es_msg =
        DecompROS::ellipsoid_array_to_ros(Es);
    es_msg.header.frame_id = "map";
    es_pub->publish(es_msg);

    max_attitude(traj, 1000);
  }

  rclcpp::spin(node);

  return 0;
}
