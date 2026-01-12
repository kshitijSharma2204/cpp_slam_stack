/**
 * @file datatypes.hpp
 * @author Kshitij Sharma
 * @brief Contains data structure definitions for KITTI dataset handling
 * @version 0.1
 * @date 2025-12-15
 *
 * @copyright Copyright (c) 2025
 *
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace slam_stack {

namespace data_types {

/// @struct PointXYZ_I
/// @brief Represents a 3D point with intensity information from LiDAR.
struct PointXYZ_I {
  float x{0};          ///> Cartesian X coordinate of the point.
  float y{0};          ///> Cartesian Y coordinate of the point.
  float z{0};          ///> Cartesian Z coordinate of the point.
  float intensity{0};  ///> Intensity value associated with the point.
};

/// @struct Timestamp
/// @brief Represents time with nanosecond precision, relative to the start of a KITTI sequence.
struct Timestamp {
  std::chrono::nanoseconds val{0};  ///> nanoseconds since start of sequence.
};

/// @struct LidarScan
/// @brief Represents a complete LiDAR scan at a specific point in time.
struct LidarScan {
  Timestamp t{};                   ///> The timestamp at which this scan was captured.
  std::vector<PointXYZ_I> points;  ///> 3D points from this scan.
  uint32_t index{0};               ///> Index for this scan in a sequence.
};

/// @struct SequenceMetadata
/// @brief Represents a sequence of LiDAR scans with associated timing and file
/// information.
struct SequenceMetadata {
  std::string seq_id;                   ///> e.g. "00"
  std::filesystem::path calib_root;     ///> The calib root directory path for dataset files
  std::filesystem::path velodyne_root;  ///> The velodyne root directory path for dataset files
  std::filesystem::path poses_root;     ///> The poses root directory path for dataset files
  std::vector<Timestamp> times;         ///> List of timestamps for each scan
  std::vector<std::filesystem::path> bin_paths;  ///> Bin files paths for each scan.
};

}  // namespace data_types
}  // namespace slam_stack
