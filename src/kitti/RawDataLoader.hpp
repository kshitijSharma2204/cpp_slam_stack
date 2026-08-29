/**
 * @file RawDataLoader.hpp
 * @author Kshitij Sharma
 * @brief Loads raw (non-deskewed) KITTI drive data: Velodyne scans, their scan-timing
 * windows, and paired OXTS frames.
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

#include "kitti/RawDataTypes.hpp"

namespace slam_stack::data_loader {

/// @struct RawDatasetPaths
/// @brief Root paths for one raw KITTI drive.
struct RawDatasetPaths {
  std::filesystem::path velodyne_points_root;  ///< Contains data/ and timestamps*.txt
  std::filesystem::path oxts_root;             ///< Contains data/ and timestamps.txt
};

/// @class RawDataLoader
/// @brief Loads a raw KITTI drive's Velodyne scans paired with scan-timing windows and
/// OXTS frames, for use in deskewing.
class RawDataLoader {
 public:
  /// @param paths Dataset root paths (configuration input).
  /// @note Constructor does not perform I/O. Call loadSequenceMetadata() explicitly.
  explicit RawDataLoader(RawDatasetPaths paths);

  RawDataLoader(const RawDataLoader&) = delete;
  RawDataLoader& operator=(const RawDataLoader&) = delete;
  RawDataLoader(RawDataLoader&&) = default;
  RawDataLoader& operator=(RawDataLoader&&) = default;
  ~RawDataLoader() = default;

  /// @brief Parse and validate drive metadata.
  /// @details Enumerates velodyne `.bin` files, parses the three raw timestamp files,
  /// loads all OXTS frames, and validates that all four sources agree on count.
  /// @return true if metadata was loaded successfully, false otherwise.
  bool loadSequenceMetadata();

  /// @brief Number of scans available after a successful loadSequenceMetadata().
  std::size_t scanCount() const noexcept;

  /// @brief Per-scan timing windows, in scan order, without loading any point clouds.
  /// @pre loadSequenceMetadata() must have been called successfully.
  const std::vector<slam_stack::data_types::RawScanWindow>& windows() const noexcept;

  /// @brief Load one raw scan, its scan-timing window, and its paired OXTS frame.
  /// @pre loadSequenceMetadata() must have been called successfully.
  /// @return RawLidarScan if index is valid and load succeeds, std::nullopt otherwise.
  std::optional<slam_stack::data_types::RawLidarScan> loadScan(uint32_t index) const;

 private:
  RawDatasetPaths paths_;
  std::vector<std::filesystem::path> bin_paths_;
  std::vector<slam_stack::data_types::RawScanWindow> windows_;
  std::vector<slam_stack::data_types::OxtsFrame> oxts_frames_;
  bool metadata_loaded_{false};
};

}  // namespace slam_stack::data_loader
