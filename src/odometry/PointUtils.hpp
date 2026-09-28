/**
 * @file PointUtils.hpp
 * @author Kshitij Sharma
 * @brief Small free functions for point distance and rigid-transform math.
 * @version 0.1
 * @date 2026-09-20
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <Eigen/Core>
#include <cmath>
#include <sophus/se3.hpp>

#include "kitti/DataTypes.hpp"

namespace slam_stack::odometry {

/// @brief Squared distance; avoids a sqrt that comparison alone doesn't need.
inline float getSquaredDistance(const slam_stack::data_types::PointXYZ_I& p1,
                                const slam_stack::data_types::PointXYZ_I& p2) {
  const float dx = p1.x - p2.x;
  const float dy = p1.y - p2.y;
  const float dz = p1.z - p2.z;
  return (dx * dx) + (dy * dy) + (dz * dz);
}

/// @brief Real Euclidean distance between two points.
inline float getDistance(const slam_stack::data_types::PointXYZ_I& p1,
                         const slam_stack::data_types::PointXYZ_I& p2) {
  return std::sqrt(getSquaredDistance(p1, p2));
}

/// @brief Convert a point's x/y/z into the Eigen vector shape Sophus transforms use.
inline Eigen::Vector3d toEigenVector3d(const slam_stack::data_types::PointXYZ_I& point) {
  return Eigen::Vector3d{point.x, point.y, point.z};
}

/// @brief Apply a rigid transform to a point's position, preserving its intensity.
inline slam_stack::data_types::PointXYZ_I transformPoint(
    const slam_stack::data_types::PointXYZ_I& point, const Sophus::SE3d& transform) {
  const Eigen::Vector3d transformed = transform * toEigenVector3d(point);
  slam_stack::data_types::PointXYZ_I result = point;
  result.x = transformed.x();
  result.y = transformed.y();
  result.z = transformed.z();
  return result;
}

}  // namespace slam_stack::odometry
