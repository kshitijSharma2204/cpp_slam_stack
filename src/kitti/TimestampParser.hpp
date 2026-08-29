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

/// @brief Parse a KITTI raw `timestamps*.txt` file.
/// @details Each line has the form `YYYY-MM-DD HH:MM:SS.fffffffff` (up to 9 fractional
/// digits). Lines are converted to nanoseconds since Unix epoch, treating the wall-clock
/// value as UTC; since these values are only ever compared to each other, the epoch
/// convention needs to be consistent, not calendar-accurate.
/// @param path Path to the timestamps file.
/// @param out_times Parsed timestamps, in file order.
/// @return true if the file opened and every line parsed successfully, false otherwise.
bool parseTimestampFile(const std::filesystem::path& path,
                        std::vector<slam_stack::data_types::Timestamp>& out_times);

}  // namespace slam_stack::kitti
