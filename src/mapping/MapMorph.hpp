/**
 * @file MapMorph.hpp
 * @author Kshitij Sharma
 * @brief Moves a displayed map from its odometry position to its loop-closed position.
 * @version 0.1
 * @date 2026-12-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <functional>
#include <sophus/se3.hpp>
#include <vector>

#include "kitti/DataTypes.hpp"

namespace slam_stack::mapping {

/// @brief Matching start and end positions of every displayed map point.
struct MapMorph {
  std::vector<Eigen::Vector3d> start;  ///< Positions under the original trajectory.
  std::vector<Eigen::Vector3d> end;    ///< Positions under the corrected trajectory.
  /// Points are in scan order: scans 0..i contribute the first scan_end[i] of them, so a
  /// viewer can reveal the map scan by scan without thinning it again.
  std::vector<std::size_t> scan_end;
};

/// @brief Decides whether a world-frame point from the given scan is displayed.
using PointFilter =
    std::function<bool(const data_types::PointXYZ_I& point, std::size_t scan_index)>;

/// @brief Thin the per-scan world points to one per voxel and attach each to its scan's
/// pose correction.
/// @param voxel_size_m Voxel edge. Grown as needed to respect max_points.
/// @return An empty morph if the three inputs differ in length or the limits are invalid.
MapMorph buildMapMorph(const std::vector<std::vector<data_types::PointXYZ_I>>& map_updates,
                       const std::vector<Sophus::SE3d>& original,
                       const std::vector<Sophus::SE3d>& corrected, float voxel_size_m,
                       std::size_t max_points, const PointFilter& keep);

/// @brief Blend positions or colors into out, resized to fit. fraction 0 gives start, 1 gives end.
void interpolate(const std::vector<Eigen::Vector3d>& start,
                 const std::vector<Eigen::Vector3d>& end, double fraction,
                 std::vector<Eigen::Vector3d>& out);

/// @brief Ease-in, ease-out curve over [0, 1]; input is clamped.
double smoothStep(double t);

}  // namespace slam_stack::mapping
