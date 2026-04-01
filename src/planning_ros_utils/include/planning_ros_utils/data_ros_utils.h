#ifndef MPL_DATA_ROS_UTILS_H
#define MPL_DATA_ROS_UTILS_H

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <mpl_basis/data_type.h>
#include <planning_ros_msgs/msg/path_array.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

inline vec_Vec3f vec2_to_vec3(const vec_Vec2f &pts2d, decimal_t z = 0) {
  vec_Vec3f pts(pts2d.size());

  for (size_t i = 0; i < pts.size(); i++)
    pts[i] = Vec3f(pts2d[i](0), pts2d[i](1), z);

  return pts;
}

inline Aff3f toTF(const geometry_msgs::msg::Pose &p) {
  Eigen::Affine3d Td;
  tf2::fromMsg(p, Td);
  return Td.cast<decimal_t>();
}

template <int Dim>
sensor_msgs::msg::PointCloud2 vec_to_cloud(const vec_Vecf<Dim> &pts,
                                           decimal_t h = 0) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(pts.size());
  cloud.is_dense = true;
  cloud.is_bigendian = false;

  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(pts.size());

  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

  for (size_t i = 0; i < pts.size(); ++i, ++iter_x, ++iter_y, ++iter_z) {
    *iter_x = static_cast<float>(pts[i](0));
    *iter_y = static_cast<float>(pts[i](1));
    *iter_z = Dim == 2 ? static_cast<float>(h) : static_cast<float>(pts[i](2));
  }
  return cloud;
}

inline vec_Vec3f cloud_to_vec(const sensor_msgs::msg::PointCloud2 &cloud) {
  vec_Vec3f pts;
  pts.resize(cloud.width * cloud.height);

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");

  for (size_t i = 0; i < pts.size(); ++i, ++iter_x, ++iter_y, ++iter_z) {
    pts[i](0) = *iter_x;
    pts[i](1) = *iter_y;
    pts[i](2) = *iter_z;
  }

  return pts;
}

inline vec_Vec3f ros_to_path(const planning_ros_msgs::msg::Path &msg) {
  vec_Vec3f path;
  for (const auto &it : msg.waypoints) path.push_back(Vec3f(it.x, it.y, it.z));
  return path;
}

template <int Dim>
planning_ros_msgs::msg::Path path_to_ros(const vec_Vecf<Dim> &path,
                                         decimal_t h = 0) {
  planning_ros_msgs::msg::Path msg;
  for (const auto &itt : path) {
    geometry_msgs::msg::Point pt;
    pt.x = itt(0);
    pt.y = itt(1);
    pt.z = Dim == 2 ? h : itt(2);
    msg.waypoints.push_back(pt);
  }
  return msg;
}

template <int Dim>
planning_ros_msgs::msg::PathArray path_array_to_ros(
    const vec_E<vec_Vecf<Dim>> &paths, decimal_t h = 0) {
  planning_ros_msgs::msg::PathArray msg;
  for (const auto &it : paths) msg.paths.push_back(path_to_ros(it, h));
  return msg;
}

template <int Dim>
planning_ros_msgs::msg::PathArray path_array_to_ros(
    const std::vector<std::pair<std::string, vec_Vecf<Dim>>> &paths,
    decimal_t h = 0) {
  planning_ros_msgs::msg::PathArray msg;
  for (const auto &it : paths) {
    planning_ros_msgs::msg::Path path_msg = path_to_ros(it.second, h);
    path_msg.name = it.first;
    msg.paths.push_back(path_msg);
  }
  return msg;
}

#endif
