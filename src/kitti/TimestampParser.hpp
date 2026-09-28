/**
 * @file TimestampParser.hpp
 * @author Kshitij Sharma
 * @brief Parses KITTI raw drives' `timestamps*.txt` files (one absolute datetime per
 * line, nanosecond precision) into Timestamp values.
 * @version 0.1
 * @date 2026-08-23
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <filesystem>
#include <vector>

#include "kitti/DataTypes.hpp"

namespace slam_stack::kitti {

/// @brief Parses a KITTI timestamps*.txt file's lines into nanoseconds since Unix
/// epoch, treated as UTC just so every value stays consistent for comparison.
bool parseTimestampFile(const std::filesystem::path& path,
                        std::vector<slam_stack::data_types::Timestamp>& out_times);

}  // namespace slam_stack::kitti
