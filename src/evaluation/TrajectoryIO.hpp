/**
 * @file TrajectoryIO.hpp
 * @author Kshitij Sharma
 * @brief Reads and writes trajectories in the KITTI pose-file format: one line per
 * pose, the row-major top 3 rows of the 4x4 transform (12 space-separated floats).
 * @version 0.1
 * @date 2026-09-20
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <filesystem>
#include <optional>
#include <sophus/se3.hpp>
#include <vector>

namespace slam_stack::evaluation {

/// @brief Write poses to `path` in the KITTI pose-file format, one line per pose.
void writeKittiPoses(const std::vector<Sophus::SE3d>& poses, const std::filesystem::path& path);

/// @brief Parse a KITTI pose file into a sequence of poses.
/// @return The parsed poses, or std::nullopt if the file could not be opened or any
/// line does not contain exactly 12 numbers.
std::optional<std::vector<Sophus::SE3d>> loadKittiPoses(const std::filesystem::path& path);

}  // namespace slam_stack::evaluation
