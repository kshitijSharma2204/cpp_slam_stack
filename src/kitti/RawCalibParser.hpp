/**
 * @file RawCalibParser.hpp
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

// Sophus's macros rely on a GNU token-pasting extension (##__VA_ARGS__) that this
// project's -Wpedantic -Werror otherwise rejects; scope the suppression to this header.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wgnu-zero-variadic-macro-arguments"
#include <sophus/se3.hpp>
#pragma GCC diagnostic pop

namespace slam_stack::kitti_raw {

/// @brief Parse a KITTI raw calibration file containing an `R: <9 floats row-major>`
/// line and a `T: <3 floats>` line into a rigid transform.
/// @param calib_file Path to `calib_velo_to_cam.txt` or `calib_imu_to_velo.txt`.
/// @return The transform if both lines are present and well-formed, std::nullopt
/// otherwise.
std::optional<Sophus::SE3d> parseRigidCalib(const std::filesystem::path& calib_file);

}  // namespace slam_stack::kitti_raw
