#include <decomp_ros_utils/data_ros_utils.h>
#include <planning_ros_utils/data_ros_utils.h>
#include <planning_ros_utils/primitive_ros_utils.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

#include "bag_writter.hpp"
#include "obstacle_config.hpp"

/// Simple test environment
struct Simple2DConfig0 : ObstacleCourse<2> {
  Simple2DConfig0() {
    Polyhedron2D rec1;
    rec1.add(Hyperplane2D(Vec2f(-1, 0), -Vec2f::UnitX()));
    rec1.add(Hyperplane2D(Vec2f(1, 0), Vec2f::UnitX()));
    rec1.add(Hyperplane2D(Vec2f(0, -1), -Vec2f::UnitY()));
    rec1.add(Hyperplane2D(Vec2f(0, 1), Vec2f::UnitY()));

    circular_obs.push_back(
        PolyhedronCircularObstacle2D(rec1, Vec2f(12, 13), 5, -0.5));
    circular_obs.push_back(
        PolyhedronCircularObstacle2D(rec1, Vec2f(10, 20), 5, -1));
    circular_obs.push_back(
        PolyhedronCircularObstacle2D(rec1, Vec2f(20, 20), 6, 1, 0.5));

    nonlinear_obs.push_back(PolyhedronNonlinearObstacle2D(
        rec1, square(Vec2f(20, 22), Vec2f(0, -1), 8, false), 0));
    nonlinear_obs.push_back(PolyhedronNonlinearObstacle2D(
        rec1, square(Vec2f(25, 14), Vec2f(0, 0.5), 10, false), 0));
    nonlinear_obs.push_back(PolyhedronNonlinearObstacle2D(
        rec1, square(Vec2f(30, 20), Vec2f(0.2, 1.5), 10, false), 0));
    nonlinear_obs.push_back(PolyhedronNonlinearObstacle2D(
        rec1, back_and_forth(Vec2f(30, 30), Vec2f(1, 1), 6, Control::VEL), -6));
    nonlinear_obs.push_back(PolyhedronNonlinearObstacle2D(
        rec1, back_and_forth(Vec2f(30, 20), Vec2f(-0.5, 1), 10, Control::VEL),
        -5));
    nonlinear_obs.push_back(PolyhedronNonlinearObstacle2D(
        rec1, back_and_forth(Vec2f(10, 3), Vec2f(-0.2, 1), 10, Control::VEL),
        -2));
    nonlinear_obs.push_back(PolyhedronNonlinearObstacle2D(
        rec1, back_and_forth(Vec2f(5, 13), Vec2f(0.8, -1), 7, Control::VEL),
        -3));

    update(0);
  }

  void update(decimal_t t) {
    linear_obs.clear();
    for (const auto& it : nonlinear_obs) {
      linear_obs.push_back(it.get_linear_obstacle(t));
      linear_obs.back().set_cov_v(0.2);
    }
    for (const auto& it : circular_obs) {
      linear_obs.push_back(it.get_linear_obstacle(t));
      linear_obs.back().set_cov_v(0.4);
    }

    if (t == 0) {
      obs_trajs_.resize(linear_obs.size());
      for (size_t i = 0; i < linear_obs.size(); i++)
        obs_trajs_[i].push_back(linear_obs[i].p());
    } else {
      for (size_t i = 0; i < linear_obs.size(); i++) {
        if ((linear_obs[i].p() - obs_trajs_[i].back()).norm() > 0.2)
          obs_trajs_[i].push_back(linear_obs[i].p());
        while (obs_trajs_[i].size() > 100)
          obs_trajs_[i].erase(obs_trajs_[i].begin());
      }
    }
  }

  vec_E<PolyhedronLinearObstacle2D> LinearObs(decimal_t t) {
    vec_E<PolyhedronLinearObstacle2D> new_linear_obs;
    for (const auto& it : linear_obs) {
      new_linear_obs.push_back(
          PolyhedronLinearObstacle2D(it.poly(t), Vec2f::Zero(), it.v()));
      new_linear_obs.back().set_cov_v(it.cov_v());
    }
    return new_linear_obs;
  }

  vec_E<Polyhedron2D> getPolyhedrons(decimal_t t) {
    vec_E<Polyhedron2D> polys;
    for (const auto& it : static_obs) polys.push_back(it.poly(t));
    for (const auto& it : linear_obs) polys.push_back(it.poly(t));
    return polys;
  }

  vec_E<Polyhedron2D> getPredictPolyhedrons() {
    vec_E<Polyhedron2D> polys;
    for (const auto& it : linear_obs) {
      for (const auto& itt : it.predict(0.5, 5, 0)) {
        polys.push_back(itt);
      }
    }
    return polys;
  }

  vec_E<vec_Vec2f> obs_trajs_;
  vec_E<PolyhedronCircularObstacle2D> circular_obs;
};

static rclcpp::Node::SharedPtr g_node;

static rclcpp::Publisher<decomp_ros_msgs::msg::PolyhedronArray>::SharedPtr predict_pub;
static rclcpp::Publisher<decomp_ros_msgs::msg::PolyhedronArray>::SharedPtr poly_pub;
static rclcpp::Publisher<planning_ros_msgs::msg::PathArray>::SharedPtr paths_pub;
static rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr sg_pub;
static rclcpp::Publisher<planning_ros_msgs::msg::PrimitiveArray>::SharedPtr blocked_prs_pub;
static rclcpp::Publisher<planning_ros_msgs::msg::PrimitiveArray>::SharedPtr cleared_prs_pub;
static rclcpp::Publisher<planning_ros_msgs::msg::PrimitiveArray>::SharedPtr prs_pub;
static std::vector<rclcpp::Publisher<planning_ros_msgs::msg::Trajectory>::SharedPtr> traj_pubs;

static std::unique_ptr<Simple2DConfig0> obs_ptr;
static std::unique_ptr<MPL::PolyMapPlanner2D> astar_ptr;
static std::unique_ptr<MPL::PolyMapPlanner2D> lpastar_ptr;

static Waypoint2D start, goal;

static std::vector<std_msgs::msg::Float32> astar_runtime_msgs, lpastar_runtime_msgs;
static std::vector<std_msgs::msg::Float32> astar_value_msgs, lpastar_value_msgs;

static decimal_t dt_;

bool plan(std::unique_ptr<MPL::PolyMapPlanner2D>& planner_ptr, int id) {
  planner_ptr->setLinearObstacles(obs_ptr->linear_obs);

  planner_ptr->setStartTime(start.t);
  if (id == 0)
    RCLCPP_WARN(g_node->get_logger(), "AStar:");
  else {
    RCLCPP_WARN(g_node->get_logger(), "LPAStar:");
    planner_ptr->updateNodes();
    auto blocked_prs_msg =
        toPrimitiveArrayROSMsg(planner_ptr->getBlockedPrimitives());
    blocked_prs_msg.header.frame_id = "map";
    blocked_prs_pub->publish(blocked_prs_msg);

    auto cleared_prs_msg =
        toPrimitiveArrayROSMsg(planner_ptr->getClearedPrimitives());
    cleared_prs_msg.header.frame_id = "map";
    cleared_prs_pub->publish(cleared_prs_msg);
  }

  auto t0 = g_node->get_clock()->now();
  if (!planner_ptr->plan(start, goal)) return false;
  double plan_dt = (g_node->get_clock()->now() - t0).seconds();
  RCLCPP_INFO(g_node->get_logger(),
              "Succeed! Takes %f sec, openset: [%zu], "
              "closeset (expanded): [%zu](%zu), total: [%zu]",
              plan_dt, planner_ptr->getOpenSet().size(),
              planner_ptr->getCloseSet().size(),
              planner_ptr->getExpandedNodes().size(),
              planner_ptr->getOpenSet().size() +
                  planner_ptr->getCloseSet().size());

  auto traj = planner_ptr->getTraj();
  planning_ros_msgs::msg::Trajectory traj_msg = toTrajectoryROSMsg(traj);
  traj_msg.header.frame_id = "map";
  traj_pubs[id]->publish(traj_msg);

  if (id == 0) {
    std_msgs::msg::Float32 runtime;
    runtime.data = plan_dt;
    astar_runtime_msgs.push_back(runtime);

    std_msgs::msg::Float32 traj_cost;
    traj_cost.data = planner_ptr->getTrajCost();
    astar_value_msgs.push_back(traj_cost);
  } else {
    std_msgs::msg::Float32 runtime;
    runtime.data = plan_dt;
    lpastar_runtime_msgs.push_back(runtime);

    std_msgs::msg::Float32 traj_cost;
    traj_cost.data = planner_ptr->getTrajCost();
    lpastar_value_msgs.push_back(traj_cost);
  }

  planner_ptr->getAllPrimitives();
  return true;
}

void replanCallback(const std_msgs::msg::Float32::SharedPtr msg) {
  static bool terminated = false;
  static decimal_t start_time = 0;
  static decimal_t plan_time = 0;
  static Trajectory2D prev_traj;
  plan_time += msg->data;
  Waypoint2D curr = prev_traj.evaluate(plan_time - (start_time - dt_));
  obs_ptr->update(plan_time);

  if ((plan_time - start_time >= 0 && !terminated) || start_time == 0) {
    if (!plan(astar_ptr, 0)) terminated = true;
    if (!plan(lpastar_ptr, 1)) terminated = true;

    RCLCPP_WARN(g_node->get_logger(),
                "Cost astar: [%f], lpastar: [%f], diff: [%f]",
                astar_ptr->getTrajCost(), lpastar_ptr->getTrajCost(),
                astar_ptr->getTrajCost() - lpastar_ptr->getTrajCost());
    prev_traj = lpastar_ptr->getTraj();

    auto linear_obs = lpastar_ptr->getLinearObstacles();
    vec_E<Polyhedron2D> polys;
    for (const auto& it : linear_obs) {
      for (const auto& itt : it.predict(0.5, 5, 0)) {
        polys.push_back(itt);
      }
    }

    decomp_ros_msgs::msg::PolyhedronArray predict_msg =
        DecompROS::polyhedron_array_to_ros(polys);
    predict_msg.header.frame_id = "map";
    predict_pub->publish(predict_msg);

    auto ws = prev_traj.getWaypoints();
    if (ws.size() <= 2)
      terminated = true;
    else {
      start = ws[1];
      start.enable_t = true;
      start_time += dt_;
      start.t = start_time;
      if (lpastar_ptr->initialized()) lpastar_ptr->getSubStateSpace(1);
      planning_ros_msgs::msg::PrimitiveArray prs_msg =
          toPrimitiveArrayROSMsg(lpastar_ptr->getAllPrimitives());
      prs_msg.header.frame_id = "map";
      prs_pub->publish(prs_msg);
    }
  }

  // Publish location of start and goal
  vec_Vec2f sg_pts;
  sg_pts.push_back(start.pos);
  sg_pts.push_back(goal.pos);
  sg_pts.push_back(curr.pos);
  auto sg_cloud = vec_to_cloud(sg_pts);
  sg_cloud.header.frame_id = "map";
  sg_pub->publish(sg_cloud);

  decomp_ros_msgs::msg::PolyhedronArray poly_msg =
      DecompROS::polyhedron_array_to_ros(obs_ptr->getPolyhedrons(0));
  poly_msg.header.frame_id = "map";
  poly_pub->publish(poly_msg);

  auto paths_msg = path_array_to_ros(obs_ptr->obs_trajs_);
  paths_msg.header.frame_id = "map";
  paths_pub->publish(paths_msg);
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("poly_map_replanner_node");

  auto replan_sub = g_node->create_subscription<std_msgs::msg::Float32>(
      "~/replan", 1, replanCallback);
  auto bound_pub = g_node->create_publisher<decomp_ros_msgs::msg::PolyhedronArray>(
      "~/bound", rclcpp::QoS(1).transient_local());

  predict_pub = g_node->create_publisher<decomp_ros_msgs::msg::PolyhedronArray>(
      "~/predicts", rclcpp::QoS(1).transient_local());
  poly_pub = g_node->create_publisher<decomp_ros_msgs::msg::PolyhedronArray>(
      "~/polyhedrons", rclcpp::QoS(1).transient_local());

  sg_pub = g_node->create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/start_and_goal", rclcpp::QoS(1).transient_local());

  traj_pubs.push_back(g_node->create_publisher<planning_ros_msgs::msg::Trajectory>(
      "~/astar", rclcpp::QoS(1).transient_local()));
  traj_pubs.push_back(g_node->create_publisher<planning_ros_msgs::msg::Trajectory>(
      "~/lpastar", rclcpp::QoS(1).transient_local()));

  paths_pub = g_node->create_publisher<planning_ros_msgs::msg::PathArray>(
      "~/paths", rclcpp::QoS(1).transient_local());

  prs_pub = g_node->create_publisher<planning_ros_msgs::msg::PrimitiveArray>(
      "~/graph", rclcpp::QoS(1).transient_local());
  blocked_prs_pub = g_node->create_publisher<planning_ros_msgs::msg::PrimitiveArray>(
      "~/blocked_primitives", rclcpp::QoS(1).transient_local());
  cleared_prs_pub = g_node->create_publisher<planning_ros_msgs::msg::PrimitiveArray>(
      "~/cleared_primitives", rclcpp::QoS(1).transient_local());

  obs_ptr.reset(new Simple2DConfig0());

  Vec2f origin, dim;
  origin(0) = g_node->declare_parameter("origin_x", 0.0);
  origin(1) = g_node->declare_parameter("origin_y", 0.0);
  dim(0) = g_node->declare_parameter("range_x", 40.0);
  dim(1) = g_node->declare_parameter("range_y", 40.0);

  // Initialize planner
  double v_max = g_node->declare_parameter("v_max", -1.0);
  double a_max = g_node->declare_parameter("a_max", -1.0);
  double u = g_node->declare_parameter("u", 1.0);
  int num = g_node->declare_parameter("num", 1);
  dt_ = g_node->declare_parameter("dt", 1.0);

  // Set input control
  vec_E<VecDf> U;
  const decimal_t du = u / num;
  for (decimal_t dx = -u; dx <= u; dx += du)
    for (decimal_t dy = -u; dy <= u; dy += du) U.push_back(Vec2f(dx, dy));

  astar_ptr.reset(new MPL::PolyMapPlanner2D(false));
  astar_ptr->setMap(origin, dim);
  astar_ptr->setStaticObstacles(obs_ptr->static_obs);
  astar_ptr->setLinearObstacles(obs_ptr->linear_obs);
  astar_ptr->setVmax(v_max);
  astar_ptr->setAmax(a_max);
  astar_ptr->setDt(dt_);
  astar_ptr->setU(U);
  astar_ptr->setTol(0.5, 0.1);
  astar_ptr->setLPAstar(false);

  lpastar_ptr.reset(new MPL::PolyMapPlanner2D(false));
  lpastar_ptr->setMap(origin, dim);
  lpastar_ptr->setStaticObstacles(obs_ptr->static_obs);
  lpastar_ptr->setLinearObstacles(obs_ptr->linear_obs);
  lpastar_ptr->setVmax(v_max);
  lpastar_ptr->setAmax(a_max);
  lpastar_ptr->setDt(dt_);
  lpastar_ptr->setU(U);
  lpastar_ptr->setTol(0.5, 0.1);
  lpastar_ptr->setLPAstar(true);

  // Set start and goal
  double start_x = g_node->declare_parameter("start_x", 0.5);
  double start_y = g_node->declare_parameter("start_y", 0.0);
  double start_vx = g_node->declare_parameter("start_vx", 0.0);
  double start_vy = g_node->declare_parameter("start_vy", 0.0);
  double goal_x = g_node->declare_parameter("goal_x", 10.0);
  double goal_y = g_node->declare_parameter("goal_y", 0.0);

  bool use_acc = g_node->declare_parameter("use_acc", false);
  bool use_jrk = g_node->declare_parameter("use_jrk", false);

  start.pos = Vec2f(start_x, start_y);
  start.vel = Vec2f(start_vx, start_vy);
  start.acc = Vec2f::Zero();
  start.jrk = Vec2f::Zero();
  start.use_pos = true;
  start.use_vel = true;
  start.use_acc = use_acc;
  start.use_jrk = use_jrk;
  start.use_yaw = false;
  start.enable_t = true;

  goal.control = start.control;
  goal.pos = Vec2f(goal_x, goal_y);
  goal.vel = Vec2f::Zero();
  goal.acc = Vec2f::Zero();
  goal.jrk = Vec2f::Zero();
  goal.enable_t = true;

  // Publish bounding box
  vec_E<Polyhedron2D> bbox;
  bbox.push_back(astar_ptr->getBoundingBox());
  decomp_ros_msgs::msg::PolyhedronArray bbox_msg =
      DecompROS::polyhedron_array_to_ros(bbox);
  bbox_msg.header.frame_id = "map";
  bound_pub->publish(bbox_msg);

  auto init = std::make_shared<std_msgs::msg::Float32>();
  init->data = 0.0;
  replanCallback(init);

  bool show_animation = g_node->declare_parameter("show_animation", true);
  if (!show_animation) {
    auto step = std::make_shared<std_msgs::msg::Float32>();
    step->data = 1.0;
    replanCallback(step);

    rclcpp::spin(g_node);
  } else {
    double hz = 10;
    rclcpp::Rate loop_rate(hz);

    double t = 0;
    while (rclcpp::ok()) {
      if (t < 20) {
        auto plan_msg = std::make_shared<std_msgs::msg::Float32>();
        plan_msg->data = 0.02;
        replanCallback(plan_msg);
        t += plan_msg->data;
      } else
        break;

      rclcpp::spin_some(g_node);
      loop_rate.sleep();
    }

    // Write results to bag
    std::string file_name = g_node->declare_parameter("file", std::string("sim"));
    write_bag(file_name, "astar_run_time",
              "std_msgs/msg/Float32", astar_runtime_msgs);
    write_bag(file_name + "_lpastar_runtime", "lpastar_run_time",
              "std_msgs/msg/Float32", lpastar_runtime_msgs);
    write_bag(file_name + "_astar_cost", "astar_traj_cost",
              "std_msgs/msg/Float32", astar_value_msgs);
    write_bag(file_name + "_lpastar_cost", "lpastar_traj_cost",
              "std_msgs/msg/Float32", lpastar_value_msgs);
  }

  return 0;
}
