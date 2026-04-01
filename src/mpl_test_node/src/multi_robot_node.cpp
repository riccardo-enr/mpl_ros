/**
 * @brief Multi-robot test node in a tunnel case
 */
#include <decomp_ros_utils/data_ros_utils.h>
#include <planning_ros_utils/data_ros_utils.h>
#include <planning_ros_utils/primitive_ros_utils.h>
#include <rclcpp/rclcpp.hpp>

#include "bag_writter.hpp"
#include "robot_team.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("multi_robot_node");

  std::string file_name = node->declare_parameter("file", std::string("sim"));
  std::string states_name = node->declare_parameter("states_name", std::string("/states"));
  std::string starts_name = node->declare_parameter("starts_name", std::string("/starts"));
  std::string polys_name = node->declare_parameter("polys_name", std::string("/polyhedrons"));
  std::string paths_name = node->declare_parameter("paths_name", std::string("/paths"));
  std::string prs_name = node->declare_parameter("prs_name", std::string("/prs"));

  auto poly_pub = node->create_publisher<decomp_ros_msgs::msg::PolyhedronArray>(
      polys_name, rclcpp::QoS(1).transient_local());
  auto bound_pub = node->create_publisher<decomp_ros_msgs::msg::PolyhedronArray>(
      "~/bound", rclcpp::QoS(1).transient_local());
  auto state_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      states_name, rclcpp::QoS(1).transient_local());
  auto start_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>(
      starts_name, rclcpp::QoS(1).transient_local());
  auto prs_pub = node->create_publisher<planning_ros_msgs::msg::PrimitiveArray>(
      prs_name, rclcpp::QoS(1).transient_local());
  auto path_pub = node->create_publisher<planning_ros_msgs::msg::PathArray>(
      paths_name, rclcpp::QoS(1).transient_local());

  Vec2f origin, dim;
  origin(0) = node->declare_parameter("origin_x", 0.0);
  origin(1) = node->declare_parameter("origin_y", -5.0);
  dim(0) = node->declare_parameter("range_x", 10.0);
  dim(1) = node->declare_parameter("range_y", 10.0);

  // Initialize planner
  double dt = node->declare_parameter("dt", 1.0);
  double v_max = node->declare_parameter("v_max", -1.0);
  double a_max = node->declare_parameter("a_max", -1.0);
  double u = node->declare_parameter("u", 1.0);
  int num = node->declare_parameter("num", 1);

  // Set input control
  vec_E<VecDf> U;
  const decimal_t du = u / num;
  for (decimal_t dx = -u; dx <= u; dx += du)
    for (decimal_t dy = -u; dy <= u; dy += du) U.push_back(Vec2f(dx, dy));

  bool use_config1 = node->declare_parameter("use_config1", true);
  bool use_config2 = node->declare_parameter("use_config2", false);

  // Set robot geometric shape
  Polyhedron2D rec;
  rec.add(Hyperplane2D(Vec2f(-0.5, 0), -Vec2f::UnitX()));
  rec.add(Hyperplane2D(Vec2f(0.5, 0), Vec2f::UnitX()));
  rec.add(Hyperplane2D(Vec2f(0, -0.5), -Vec2f::UnitY()));
  rec.add(Hyperplane2D(Vec2f(0, 0.5), Vec2f::UnitY()));

  std::unique_ptr<HomogeneousRobotTeam<2>> robot_team;
  if (use_config1)
    robot_team.reset(new Team1(0.01));
  else if (use_config2)
    robot_team.reset(new Team2(0.01));
  else
    robot_team.reset(new HomogeneousRobotTeam<2>());
  robot_team->set_v_max(v_max);
  robot_team->set_a_max(a_max);
  robot_team->set_u(U);
  robot_team->set_dt(dt);
  robot_team->set_map(origin, dim);
  robot_team->set_geometry(rec);

  robot_team->init();

  vec_E<Polyhedron2D> bbox;
  bbox.push_back(robot_team->get_robots().front()->get_bbox());
  decomp_ros_msgs::msg::PolyhedronArray bbox_msg =
      DecompROS::polyhedron_array_to_ros(bbox);
  bbox_msg.header.frame_id = "map";
  bbox_msg.header.stamp = node->get_clock()->now();
  bound_pub->publish(bbox_msg);

  // Start the replan loop
  rclcpp::Rate loop_rate(100);
  decimal_t update_t = 0.01;
  decimal_t time = 0;
  decimal_t prev_time = -1000;
  auto t0 = node->get_clock()->now();

  std::vector<sensor_msgs::msg::PointCloud2> state_msgs;
  std::vector<sensor_msgs::msg::PointCloud2> start_msgs;
  std::vector<decomp_ros_msgs::msg::PolyhedronArray> poly_msgs;
  std::vector<planning_ros_msgs::msg::PathArray> path_msgs;
  std::vector<planning_ros_msgs::msg::PrimitiveArray> prs_msgs;
  while (rclcpp::ok()) {
    time += update_t;

    if (!robot_team->update_decentralized(time)) {
      RCLCPP_INFO(node->get_logger(), "Robot fails to plan, ABORT!");
      break;
    }

    auto poly_obs = robot_team->get_obs();

    // Visualizing current status at 10 Hz
    if (time - prev_time >= 0.1) {
      for (auto& it : poly_obs) {
        for (auto& itt : it.vs_) itt.p_ -= itt.n_ * 0.25;
      }

      decomp_ros_msgs::msg::PolyhedronArray poly_msg =
          DecompROS::polyhedron_array_to_ros(poly_obs);
      poly_msg.header.frame_id = "map";
      poly_msg.header.stamp = t0 + rclcpp::Duration::from_seconds(time);
      poly_pub->publish(poly_msg);
      poly_msgs.push_back(poly_msg);

      vec_E<vec_Vec2f> path_array;
      vec_Vec2f states;
      vec_Vec2f starts;
      for (auto& it : robot_team->get_robots()) {
        starts.push_back(it->get_start().pos);
        states.push_back(it->get_state(time).pos);
        path_array.push_back(it->get_history());
      }

      auto path_msg = path_array_to_ros(path_array);
      path_msg.header.frame_id = "map";
      path_msg.header.stamp = t0 + rclcpp::Duration::from_seconds(time);
      path_pub->publish(path_msg);
      path_msgs.push_back(path_msg);

      auto state_msg = vec_to_cloud(states);
      state_msg.header.frame_id = "map";
      state_msg.header.stamp = t0 + rclcpp::Duration::from_seconds(time);
      state_pub->publish(state_msg);
      state_msgs.push_back(state_msg);

      auto start_msg = vec_to_cloud(starts);
      start_msg.header.frame_id = "map";
      start_msg.header.stamp = t0 + rclcpp::Duration::from_seconds(time);
      start_pub->publish(start_msg);
      start_msgs.push_back(start_msg);

      vec_E<Primitive2D> prs_array;
      for (auto& it : robot_team->get_robots()) {
        auto prs = it->get_primitives();
        prs_array.insert(prs_array.end(), prs.begin(), prs.end());
      }

      auto prs_msg = toPrimitiveArrayROSMsg(prs_array);
      prs_msg.header.frame_id = "map";
      prs_msg.header.stamp = t0 + rclcpp::Duration::from_seconds(time);
      prs_pub->publish(prs_msg);
      prs_msgs.push_back(prs_msg);

      prev_time = time;
    }

    if (robot_team->finished(time)) {
      RCLCPP_INFO(node->get_logger(), "All robots reached!");
      break;
    }

    rclcpp::spin_some(node);
    loop_rate.sleep();
  }

  RCLCPP_WARN(node->get_logger(), "Total time: %f",
              (node->get_clock()->now() - t0).seconds());

  // Write to bag using rosbag2
  write_bag(file_name + "_starts", starts_name,
            "sensor_msgs/msg/PointCloud2", start_msgs);
  write_bag(file_name + "_states", states_name,
            "sensor_msgs/msg/PointCloud2", state_msgs);
  write_bag(file_name + "_polys", polys_name,
            "decomp_ros_msgs/msg/PolyhedronArray", poly_msgs);
  write_bag(file_name + "_paths", paths_name,
            "planning_ros_msgs/msg/PathArray", path_msgs);
  write_bag(file_name + "_prs", prs_name,
            "planning_ros_msgs/msg/PrimitiveArray", prs_msgs);

  return 0;
}
