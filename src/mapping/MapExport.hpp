/**
 * @file MapExport.hpp
 * @author Kshitij Sharma
 * @brief Writes the keyframe map as a point cloud file.
 * @version 0.1
 * @date 2026-12-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <filesystem>
#include <sophus/se3.hpp>
#include <vector>

#include "mapping/KeyframeStore.hpp"

namespace slam_stack::mapping {

/// @brief Write every keyframe's points, placed at the given poses, as a binary PLY with
/// x, y, z and intensity. poses[i] replaces keyframes[i].pose.
/// @return False if the sizes disagree or the file could not be fully written.
bool writeMapPly(const std::vector<Keyframe>& keyframes, const std::vector<Sophus::SE3d>& poses,
                 const std::filesystem::path& path);

}  // namespace slam_stack::mapping
