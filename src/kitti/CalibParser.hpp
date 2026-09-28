/**
 * @file CalibParser.hpp
 * @author Kshitij Sharma
 * @brief Parses KITTI raw calibration files (`calib_velo_to_cam.txt`,
 * `calib_imu_to_velo.txt`) into rigid transforms.
 * @version 0.1
 * @date 2026-08-23
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <filesystem>
#include <optional>

#include <sophus/se3.hpp>

namespace slam_stack::kitti {

/// @brief Reads a calib_velo_to_cam.txt or calib_imu_to_velo.txt file's R and T lines
/// into a rigid transform, returning nullopt if either line is missing or malformed.
std::optional<Sophus::SE3d> parseRigidCalib(const std::filesystem::path& calib_file);

}  // namespace slam_stack::kitti
