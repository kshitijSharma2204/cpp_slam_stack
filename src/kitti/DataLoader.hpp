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
};

/// @class DataLoader
/// @brief Loads a KITTI raw drive's Velodyne scans paired with scan-timing windows and
/// OXTS frames, for use in deskewing.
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

  /// @brief Parse and validate drive metadata.
  /// @details Enumerates velodyne `.bin` files, parses the three raw timestamp files,
  /// loads all OXTS frames, and validates that all four sources agree on count.
  /// @return true if metadata was loaded successfully, false otherwise.
  bool loadSequenceMetadata();

  /// @brief Number of scans available after a successful loadSequenceMetadata().
  std::size_t scanCount() const noexcept;

  /// @brief Per-scan timing windows, in scan order, without loading any point clouds.
  /// @pre loadSequenceMetadata() must have been called successfully.
  const std::vector<slam_stack::data_types::ScanWindow>& windows() const noexcept;

  /// @brief Load one scan, its scan-timing window, and its paired OXTS frame.
  /// @pre loadSequenceMetadata() must have been called successfully.
  /// @return LidarScan if index is valid and load succeeds, std::nullopt otherwise.
  std::optional<slam_stack::data_types::LidarScan> loadScan(uint32_t index) const;

 private:
  DatasetPaths paths_;
  std::vector<std::filesystem::path> bin_paths_;
  std::vector<slam_stack::data_types::ScanWindow> windows_;
  std::vector<slam_stack::data_types::OxtsFrame> oxts_frames_;
  bool metadata_loaded_{false};
};

}  // namespace slam_stack::data_loader
