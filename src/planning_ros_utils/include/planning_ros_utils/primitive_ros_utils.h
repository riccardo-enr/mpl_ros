/**
 * @file primitive_ros_utils.h
 * @brief Interface between primitive classes and ROS 2
 */
#ifndef MPL_PRIMITIVE_ROS_UTILS_H
#define MPL_PRIMITIVE_ROS_UTILS_H
#include <mpl_basis/trajectory.h>
#include <planning_ros_msgs/msg/primitive_array.hpp>
#include <planning_ros_msgs/msg/trajectory.hpp>

/// Primitive2D to primitive ROS message
inline planning_ros_msgs::msg::Primitive toPrimitiveROSMsg(const Primitive2D &pr,
                                                           double z = 0) {
  const auto cx = pr.pr(0).coeff();
  const auto cy = pr.pr(1).coeff();
  const auto cyaw = pr.pr_yaw().coeff();
  Vec6f cz = Vec6f::Zero();
  cz[5] = z;
  planning_ros_msgs::msg::Primitive msg;
  msg.cx.resize(6);
  msg.cy.resize(6);
  msg.cz.resize(6);
  msg.cyaw.resize(6);
  for (int i = 0; i < 6; i++) {
    msg.cx[i] = cx(i);
    msg.cy[i] = cy(i);
    msg.cz[i] = cz(i);
    msg.cyaw[i] = cyaw(i);
  }
  msg.t = pr.t();

  return msg;
}

/// Primitive3D to primitive ROS message
inline planning_ros_msgs::msg::Primitive toPrimitiveROSMsg(const Primitive3D &pr) {
  const auto cx = pr.pr(0).coeff();
  const auto cy = pr.pr(1).coeff();
  const auto cz = pr.pr(2).coeff();
  const auto cyaw = pr.pr_yaw().coeff();
  planning_ros_msgs::msg::Primitive msg;
  msg.cx.resize(6);
  msg.cy.resize(6);
  msg.cz.resize(6);
  msg.cyaw.resize(6);
  for (int i = 0; i < 6; i++) {
    msg.cx[i] = cx(i);
    msg.cy[i] = cy(i);
    msg.cz[i] = cz(i);
    msg.cyaw[i] = cyaw(i);
  }
  msg.t = pr.t();

  return msg;
}

/// Multiple Primitive2D to Primitive array ROS message
inline planning_ros_msgs::msg::PrimitiveArray toPrimitiveArrayROSMsg(
    const vec_E<Primitive2D> &prs, double z = 0) {
  planning_ros_msgs::msg::PrimitiveArray msg;
  for (const auto &pr : prs) msg.primitives.push_back(toPrimitiveROSMsg(pr, z));
  return msg;
}

/// Multiple Primitive3D to Primitive array ROS message
inline planning_ros_msgs::msg::PrimitiveArray toPrimitiveArrayROSMsg(
    const vec_E<Primitive3D> &prs) {
  planning_ros_msgs::msg::PrimitiveArray msg;
  for (const auto &pr : prs) msg.primitives.push_back(toPrimitiveROSMsg(pr));
  return msg;
}

/// Trajectory2D class to trajectory ROS message
inline planning_ros_msgs::msg::Trajectory toTrajectoryROSMsg(
    const Trajectory2D &traj, double z = 0) {
  planning_ros_msgs::msg::Trajectory msg;
  for (const auto &seg : traj.segs)
    msg.primitives.push_back(toPrimitiveROSMsg(seg, z));

  if (traj.lambda().exist()) {
    auto l = traj.lambda();
    msg.lambda_segs.resize(l.segs.size());
    for (int i = 0; i < (int)l.segs.size(); i++) {
      msg.lambda_segs[i].dt = l.segs[i].dT;
      msg.lambda_segs[i].ti = l.segs[i].ti;
      msg.lambda_segs[i].tf = l.segs[i].tf;
      msg.lambda_segs[i].ca.resize(4);
      for (int j = 0; j < 4; j++) msg.lambda_segs[i].ca[j] = l.segs[i].a(j);
    }
  }
  return msg;
}

/// Trajectory3D class to trajectory ROS message
inline planning_ros_msgs::msg::Trajectory toTrajectoryROSMsg(
    const Trajectory3D &traj) {
  planning_ros_msgs::msg::Trajectory msg;
  for (const auto &seg : traj.segs)
    msg.primitives.push_back(toPrimitiveROSMsg(seg));

  if (traj.lambda().exist()) {
    auto l = traj.lambda();
    msg.lambda_segs.resize(l.segs.size());
    for (int i = 0; i < (int)l.segs.size(); i++) {
      msg.lambda_segs[i].dt = l.segs[i].dT;
      msg.lambda_segs[i].ti = l.segs[i].ti;
      msg.lambda_segs[i].tf = l.segs[i].tf;
      msg.lambda_segs[i].ca.resize(4);
      for (int j = 0; j < 4; j++) msg.lambda_segs[i].ca[j] = l.segs[i].a(j);
    }
  }
  return msg;
}

/// ROS message to Primitive2D class
inline Primitive2D toPrimitive2D(const planning_ros_msgs::msg::Primitive &pr) {
  Vec6f cx, cy, cyaw;
  for (int i = 0; i < 6; i++) {
    cx(i) = pr.cx[i];
    cy(i) = pr.cy[i];
    cyaw(i) = pr.cyaw[i];
  }
  vec_E<Vec6f> cs;
  cs.push_back(cx);
  cs.push_back(cy);
  cs.push_back(cyaw);

  return Primitive2D(cs, pr.t, Control::SNPxYAW);
}

/// ROS message to Primitive3D class
inline Primitive3D toPrimitive3D(const planning_ros_msgs::msg::Primitive &pr) {
  Vec6f cx, cy, cz, cyaw;
  for (int i = 0; i < 6; i++) {
    cx(i) = pr.cx[i];
    cy(i) = pr.cy[i];
    cz(i) = pr.cz[i];
    cyaw(i) = pr.cyaw[i];
  }
  vec_E<Vec6f> cs;
  cs.push_back(cx);
  cs.push_back(cy);
  cs.push_back(cz);
  cs.push_back(cyaw);

  return Primitive3D(cs, pr.t, Control::SNPxYAW);
}

/// ROS message to Trajectory2D class
inline Trajectory2D toTrajectory2D(
    const planning_ros_msgs::msg::Trajectory &traj_msg) {
  // Constructor from ros msg
  Trajectory2D traj;
  traj.taus.push_back(0);
  for (const auto &it : traj_msg.primitives) {
    traj.segs.push_back(toPrimitive2D(it));
    traj.taus.push_back(traj.taus.back() + it.t);
  }

  if (!traj_msg.lambda_segs.empty()) {
    Lambda l;
    for (int i = 0; i < (int)traj_msg.lambda_segs.size(); i++) {
      LambdaSeg seg;
      seg.a(0) = traj_msg.lambda_segs[i].ca[0];
      seg.a(1) = traj_msg.lambda_segs[i].ca[1];
      seg.a(2) = traj_msg.lambda_segs[i].ca[2];
      seg.a(3) = traj_msg.lambda_segs[i].ca[3];
      seg.ti = traj_msg.lambda_segs[i].ti;
      seg.tf = traj_msg.lambda_segs[i].tf;
      seg.dT = traj_msg.lambda_segs[i].dt;
      l.segs.push_back(seg);
      traj.total_t_ += seg.dT;
    }
    traj.lambda_ = l;
    std::vector<decimal_t> ts;
    for (const auto &tau : traj.taus) ts.push_back(traj.lambda_.getT(tau));
    traj.Ts = ts;
  } else
    traj.total_t_ = traj.taus.back();
  return traj;
}

/// ROS message to Trajectory3D class
inline Trajectory3D toTrajectory3D(
    const planning_ros_msgs::msg::Trajectory &traj_msg) {
  Trajectory3D traj;
  traj.taus.push_back(0);
  for (const auto &it : traj_msg.primitives) {
    traj.segs.push_back(toPrimitive3D(it));
    traj.taus.push_back(traj.taus.back() + it.t);
  }

  if (!traj_msg.lambda_segs.empty()) {
    Lambda l;
    for (int i = 0; i < (int)traj_msg.lambda_segs.size(); i++) {
      LambdaSeg seg;
      seg.a(0) = traj_msg.lambda_segs[i].ca[0];
      seg.a(1) = traj_msg.lambda_segs[i].ca[1];
      seg.a(2) = traj_msg.lambda_segs[i].ca[2];
      seg.a(3) = traj_msg.lambda_segs[i].ca[3];
      seg.ti = traj_msg.lambda_segs[i].ti;
      seg.tf = traj_msg.lambda_segs[i].tf;
      seg.dT = traj_msg.lambda_segs[i].dt;
      l.segs.push_back(seg);
      traj.total_t_ += seg.dT;
    }
    traj.lambda_ = l;
    std::vector<decimal_t> ts;
    for (const auto &tau : traj.taus) ts.push_back(traj.lambda_.getT(tau));
    traj.Ts = ts;
  } else
    traj.total_t_ = traj.taus.back();
  return traj;
}

#endif
