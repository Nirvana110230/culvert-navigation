#pragma once

#include "culvert_livo_adapter/kinematics.hpp"

namespace culvert
{
struct DirectionalFix
{
  int64_t stamp;
  int64_t full_anchor_stamp;
  int64_t valid_until;
  Transform map_lidar;
  Vector weak_axis_map;
  double longitudinal_uncertainty_m;
};

inline std::optional<Vector> horizontal_weak_axis(const Vector &axis)
{
  if (!axis.allFinite() || std::abs(axis.norm() - 1.) > .05 || std::abs(axis.z()) > .10) {
    return {};
  }
  return Vector(axis.x(), axis.y(), 0.).normalized();
}

inline double map_yaw_innovation(const Transform &predicted, const Transform &observed)
{
  // Closest rotation about map +Z to the relative map-frame rotation.
  const Eigen::Matrix3d relative = observed.linear() * predicted.linear().transpose();
  return std::atan2(relative(1, 0) - relative(0, 1), relative(0, 0) + relative(1, 1));
}

inline Transform apply_directional_overlay(
  const Transform &full, const Vector &lidar_in_odom, const Vector &axis, double lateral, double yaw)
{
  Transform corrected = full;
  corrected.linear() = Eigen::AngleAxisd(yaw, Vector::UnitZ()) * full.linear();
  const Vector pivot = full * lidar_in_odom;
  const Vector normal = Vector::UnitZ().cross(axis);
  corrected.translation() = pivot + lateral * normal - corrected.linear() * lidar_in_odom;
  return corrected;
}
}  // namespace culvert
