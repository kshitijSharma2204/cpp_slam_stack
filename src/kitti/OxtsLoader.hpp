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

#include "kitti/RawDataTypes.hpp"

namespace slam_stack::kitti_raw {

/// @brief Load every OXTS frame for a raw drive.
/// @param oxts_root Directory containing `data/*.txt` (one frame per file, sorted by
/// filename) and `timestamps.txt` (one line per frame, same order).
/// @return Frames in file order if the data-file count matches the timestamp count and
/// every line parses successfully, std::nullopt otherwise.
std::optional<std::vector<slam_stack::data_types::OxtsFrame>> loadOxtsFrames(
    const std::filesystem::path& oxts_root);

}  // namespace slam_stack::kitti_raw
