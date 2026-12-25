/**
 * @file DataLoader.hpp
 * @author Kshitij Sharma
 * @brief Loads KITTI raw drive data: Velodyne scans, their scan-timing windows, and
 * paired OXTS frames.
 * @version 0.1
 * @date 2026-08-23
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <vector>

#include "kitti/DataTypes.hpp"

namespace slam_stack::data_loader {

/// @struct DatasetPaths
/// @brief Root paths for one KITTI raw drive.
struct DatasetPaths {
  std::filesystem::path velodyne_points_root;  ///< Contains data/ and timestamps*.txt
  std::filesystem::path oxts_root;             ///< Contains data/ and timestamps.txt

  /// Angle (deg) every point is raised by on load. Compensates the known intrinsic bias of
  /// KITTI's HDL-64E, for which KISS-ICP uses 0.205; 0 leaves points untouched.
  double vertical_angle_offset_deg{0.0};
};

/// @brief Rotate a sensor-frame point upward about the horizontal axis perpendicular to its
/// bearing, preserving its range. Points on the vertical axis are returned unchanged.
slam_stack::data_types::PointXYZ_I correctVerticalAngle(
    const slam_stack::data_types::PointXYZ_I& point, double offset_rad);

/// @brief Loads a KITTI raw drive's Velodyne scans, paired with their scan-timing
/// windows and OXTS frames, so a deskew step can use them together.
class DataLoader {
 public:
  /// @param paths Dataset root paths (configuration input).
  /// @note Constructor does not perform I/O. Call loadSequenceMetadata() explicitly.
  explicit DataLoader(DatasetPaths paths);

  DataLoader(const DataLoader&) = delete;
  DataLoader& operator=(const DataLoader&) = delete;
  DataLoader(DataLoader&&) = default;
  DataLoader& operator=(DataLoader&&) = default;
  ~DataLoader() = default;

  /// @brief Enumerates the scan files, parses timestamps and OXTS frames, and checks
  /// that all four sources agree on count before this loader is considered ready.
  bool loadSequenceMetadata();

  /// @brief Number of scans available after a successful loadSequenceMetadata().
  std::size_t scanCount() const noexcept;

  /// @brief Per-scan timing windows, in scan order, without loading any point clouds.
  /// @pre loadSequenceMetadata() must have been called successfully.
  const std::vector<slam_stack::data_types::ScanWindow>& windows() const noexcept;

  /// @brief Loads one scan with its timing window and OXTS frame, once
  /// loadSequenceMetadata() has already succeeded.
  std::optional<slam_stack::data_types::LidarScan> loadScan(uint32_t index) const;

 private:
  DatasetPaths paths_;  ///< Configured root paths.
  std::vector<std::filesystem::path> bin_paths_;  ///< Sorted per-scan .bin files.
  std::vector<slam_stack::data_types::ScanWindow> windows_;  ///< Per-scan timing, scan order.
  std::vector<slam_stack::data_types::OxtsFrame> oxts_frames_;  ///< Per-scan OXTS frames.
  bool metadata_loaded_{false};  ///< Set by loadSequenceMetadata().
};

}  // namespace slam_stack::data_loader
