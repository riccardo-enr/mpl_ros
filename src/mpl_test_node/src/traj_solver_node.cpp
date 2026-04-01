#include <mpl_traj_solver/traj_solver.h>
#include <planning_ros_utils/data_ros_utils.h>
#include <planning_ros_utils/primitive_ros_utils.h>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("traj_solver_node");

  auto min_vel_traj_pub = node->create_publisher<planning_ros_msgs::msg::Trajectory>(
      "~/min_vel_trajectory", rclcpp::QoS(1).transient_local());
  auto min_acc_traj_pub = node->create_publisher<planning_ros_msgs::msg::Trajectory>(
      "~/min_acc_trajectory", rclcpp::QoS(1).transient_local());
  auto min_jrk_traj_pub = node->create_publisher<planning_ros_msgs::msg::Trajectory>(
      "~/min_jrk_trajectory", rclcpp::QoS(1).transient_local());
  auto min_snp_traj_pub = node->create_publisher<planning_ros_msgs::msg::Trajectory>(
      "~/min_snp_trajectory", rclcpp::QoS(1).transient_local());

  auto path_pub = node->create_publisher<planning_ros_msgs::msg::Path>(
      "~/path", rclcpp::QoS(1).transient_local());

  // Standard header
  std_msgs::msg::Header header;
  header.frame_id = std::string("map");

  vec_Vec3f path;
  path.push_back(Vec3f(0, 0, 0));
  path.push_back(Vec3f(1, 0, 0));
  path.push_back(Vec3f(2, 1, 0));
  path.push_back(Vec3f(5, 1, 0));

  auto path_msg = path_to_ros(path);
  path_msg.header = header;
  path_pub->publish(path_msg);

  /// Min Vel Traj
  {
    TrajSolver3D traj_solver(Control::VEL);
    traj_solver.setPath(path);
    const auto traj = traj_solver.solve();
    planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
    traj_msg.header = header;
    min_vel_traj_pub->publish(traj_msg);
  }
  /// Min Acc Traj
  {
    TrajSolver3D traj_solver(Control::ACC);
    traj_solver.setPath(path);
    const auto traj = traj_solver.solve();
    planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
    traj_msg.header = header;
    min_acc_traj_pub->publish(traj_msg);
  }
  /// Min Jrk Traj
  {
    TrajSolver3D traj_solver(Control::JRK);
    traj_solver.setPath(path);
    const auto traj = traj_solver.solve();
    planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
    traj_msg.header = header;
    min_jrk_traj_pub->publish(traj_msg);
  }
  /// Min Snp Traj
  {
    TrajSolver3D traj_solver(Control::SNP);
    traj_solver.setPath(path);
    const auto traj = traj_solver.solve();
    planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
    traj_msg.header = header;
    min_snp_traj_pub->publish(traj_msg);
  }

  rclcpp::spin(node);

  return 0;
}
