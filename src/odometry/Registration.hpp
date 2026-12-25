/**
 * @file Registration.hpp
 * @author Kshitij Sharma
 * @brief Robust point-to-point ICP against a VoxelMap, shared by odometry and loop closure.
 * @version 0.1
 * @date 2026-12-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <sophus/se3.hpp>
#include <vector>

#include "kitti/DataTypes.hpp"
#include "odometry/VoxelMap.hpp"

namespace slam_stack::odometry {

/// @brief Outcome of one ICP registration.
struct RegistrationResult {
  Sophus::SE3d pose;      ///< Estimated map_from_frame.
  bool converged{false};  ///< False if max_iterations was reached first.
};

/// @brief Applies transform to every point, preserving intensity.
std::vector<slam_stack::data_types::PointXYZ_I> transformPoints(
    const std::vector<slam_stack::data_types::PointXYZ_I>& points, const Sophus::SE3d& transform);

/// @brief Iterative point-to-map ICP from initial_guess until convergence or max_iterations.
/// @param max_correspondence_dist Matching gate (m). The map searches only adjacent voxels,
/// so a gate larger than its voxel size is not fully honored.
/// @param kappa Geman-McClure scale, in squared meters.
RegistrationResult alignPointsToMap(const std::vector<slam_stack::data_types::PointXYZ_I>& frame,
                                    VoxelMap& map, const Sophus::SE3d& initial_guess,
                                    double max_correspondence_dist, double kappa,
                                    int max_iterations = 500);

}  // namespace slam_stack::odometry
