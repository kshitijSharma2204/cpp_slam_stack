/**
 * @file OxtsLoader.hpp
 * @author Kshitij Sharma
 * @brief Loads all OXTS (GPS/IMU) frames for a KITTI raw drive.
 * @version 0.1
 * @date 2026-08-23
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <filesystem>
#include <optional>
#include <vector>

#include "kitti/DataTypes.hpp"

namespace slam_stack::kitti {

/// @brief Loads every OXTS frame under oxts_root, in file order, or returns nullopt if
/// the data-file and timestamp counts disagree or any line fails to parse.
std::optional<std::vector<slam_stack::data_types::OxtsFrame>> loadOxtsFrames(
    const std::filesystem::path& oxts_root);

}  // namespace slam_stack::kitti
