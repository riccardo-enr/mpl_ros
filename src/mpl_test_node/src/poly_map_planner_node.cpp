#include <decomp_ros_utils/data_ros_utils.h>
#include <planning_ros_utils/data_ros_utils.h>
#include <planning_ros_utils/primitive_ros_utils.h>
#include <rclcpp/rclcpp.hpp>

#include "obstacle_config.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("poly_map_planner_node");

  auto poly_pub =
      node->create_publisher<decomp_ros_msgs::msg::PolyhedronArray>("~/polyhedrons", rclcpp::QoS(1).transient_local());
  auto bound_pub =
      node->create_publisher<decomp_ros_msgs::msg::PolyhedronArray>("~/bound", rclcpp::QoS(1).transient_local());
  auto sg_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("~/start_and_goal", rclcpp::QoS(1).transient_local());
  auto traj_pub =
      node->create_publisher<planning_ros_msgs::msg::Trajectory>("~/trajectory", rclcpp::QoS(1).transient_local());
  auto ps_pub =
      node->create_publisher<sensor_msgs::msg::PointCloud2>("~/ps", rclcpp::QoS(1).transient_local());

  bool use_config0 = node->declare_parameter("use_config0", true);
  bool use_config1 = node->declare_parameter("use_config1", false);

  std::unique_ptr<ObstacleCourse<2>> obs_ptr;
  if (use_config0)
    obs_ptr.reset(new ObstacleCourse2DConfig0());
  else if (use_config1)
    obs_ptr.reset(new ObstacleCourse2DConfig1());
  else
    obs_ptr.reset(new ObstacleCourse<2>());

  Vec2f origin, dim;
  origin(0) = node->declare_parameter("origin_x", 0.0);
  origin(1) = node->declare_parameter("origin_y", -2.5);
  dim(0) = node->declare_parameter("range_x", 20.0);
  dim(1) = node->declare_parameter("range_y", 5.0);

  // Initialize planner
  double dt = node->declare_parameter("dt", 1.0);
  double v_max = node->declare_parameter("v_max", -1.0);
  double a_max = node->declare_parameter("a_max", -1.0);
  double u = node->declare_parameter("u", 1.0);
  int num = node->declare_parameter("num", 1);

  std::unique_ptr<MPL::PolyMapPlanner2D> planner_ptr;
  planner_ptr.reset(new MPL::PolyMapPlanner2D(true));
  planner_ptr->setMap(origin, dim);
  planner_ptr->setStaticObstacles(obs_ptr->static_obs);
  planner_ptr->setLinearObstacles(obs_ptr->linear_obs);
  planner_ptr->setNonlinearObstacles(obs_ptr->nonlinear_obs);
  planner_ptr->setVmax(v_max);
  planner_ptr->setAmax(a_max);
  planner_ptr->setDt(dt);
  planner_ptr->setTol(1.0, 1.0);

  // Set start and goal
  double start_x = node->declare_parameter("start_x", 0.5);
  double start_y = node->declare_parameter("start_y", 0.0);
  double start_vx = node->declare_parameter("start_vx", 0.0);
  double start_vy = node->declare_parameter("start_vy", 0.0);
  double goal_x = node->declare_parameter("goal_x", 10.0);
  double goal_y = node->declare_parameter("goal_y", 0.0);

  bool use_acc = node->declare_parameter("use_acc", false);
  bool use_jrk = node->declare_parameter("use_jrk", false);

  Waypoint2D start;
  start.pos = Vec2f(start_x, start_y);
  start.vel = Vec2f(start_vx, start_vy);
  start.acc = Vec2f::Zero();
  start.jrk = Vec2f::Zero();
  start.use_pos = true;
  start.use_vel = true;
  start.use_acc = use_acc;
  start.use_jrk = use_jrk;
  start.use_yaw = false;

  Waypoint2D goal(start.control);
  goal.pos = Vec2f(goal_x, goal_y);
  goal.vel = Vec2f::Zero();
  goal.acc = Vec2f::Zero();
  goal.jrk = Vec2f::Zero();

  // Set input control
  vec_E<VecDf> U;
  const decimal_t du = u / num;
  for (decimal_t dx = -u; dx <= u; dx += du)
    for (decimal_t dy = -u; dy <= u; dy += du) U.push_back(Vec2f(dx, dy));
  planner_ptr->setU(U);

  auto t0 = node->get_clock()->now();
  if (!planner_ptr->plan(start, goal)) {
    RCLCPP_WARN(node->get_logger(),
                "Failed! Takes %f sec for planning, expand [%zu] nodes",
                (node->get_clock()->now() - t0).seconds(),
                planner_ptr->getCloseSet().size());
    return -1;
  }
  RCLCPP_INFO(node->get_logger(),
              "Succeed! Takes %f sec for planning, expand [%zu] nodes",
              (node->get_clock()->now() - t0).seconds(),
              planner_ptr->getCloseSet().size());

  // Publish trajectory
  auto traj = planner_ptr->getTraj();
  planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
  traj_msg.header.frame_id = "map";
  traj_pub->publish(traj_msg);

  printf(
      "================== Traj -- total J(VEL): %f, J(ACC): %F, J(JRK): %f, "
      "total time: %f\n",
      traj.J(Control::VEL), traj.J(Control::ACC), traj.J(Control::SNP),
      traj.getTotalTime());

  // Publish expanded nodes
  auto ps = vec_to_cloud(planner_ptr->getCloseSet());
  ps.header.frame_id = "map";
  ps_pub->publish(ps);

  vec_E<Polyhedron2D> bbox;
  bbox.push_back(planner_ptr->getBoundingBox());
  decomp_ros_msgs::msg::PolyhedronArray bbox_msg =
      DecompROS::polyhedron_array_to_ros(bbox);
  bbox_msg.header.frame_id = "map";
  bound_pub->publish(bbox_msg);

  // Show animation
  rclcpp::Rate loop_rate(10);

  t0 = node->get_clock()->now();
  while (rclcpp::ok()) {
    double anim_dt = (node->get_clock()->now() - t0).seconds();
    if (anim_dt < traj.getTotalTime()) {
      vec_E<Polyhedron2D> poly_obs = planner_ptr->getPolyhedrons(anim_dt);
      decomp_ros_msgs::msg::PolyhedronArray poly_msg =
          DecompROS::polyhedron_array_to_ros(poly_obs);
      poly_msg.header.frame_id = "map";
      poly_pub->publish(poly_msg);

      auto curr = traj.evaluate(anim_dt);
      vec_Vec2f sg_pts;
      sg_pts.push_back(curr.pos);
      sg_pts.push_back(Vec2f(goal_x, goal_y));
      auto sg_cloud = vec_to_cloud(sg_pts);
      sg_cloud.header.frame_id = "map";
      sg_pub->publish(sg_cloud);
    } else
      t0 = node->get_clock()->now();

    rclcpp::spin_some(node);
    loop_rate.sleep();
  }

  return 0;
}
