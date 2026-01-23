/**
 * @file DataLoader.hpp
 * @author Kshitij Sharma
 * @brief Interface for loading KITTI odometry LiDAR data.
 *
 * Declares the DataLoader class used to parse sequence metadata
 * and load individual LiDAR scans from the KITTI dataset.
 *
 * @version 0.1
 * @date 2026-01-12
 */

#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "DataTypes.hpp"

namespace slam_stack::data_loader {

/// @struct DatasetPaths
/// @brief Holds dataset root paths for KITTI odometry.
struct DatasetPaths {
  std::filesystem::path calib_root;     ///< Root containing times.txt and calib.txt
  std::filesystem::path velodyne_root;  ///< Root containing velodyne .bin files
  std::filesystem::path poses_root;     ///< Root containing ground-truth poses (optional for later)
};
class DataLoader {
 public:
  /// @brief Construct a loader for a specific KITTI sequence.
  /// @param seq Sequence identifier (e.g. "00")
  /// @param paths Dataset root paths (configuration input)
  /// @note Constructor does not perform I/O. Call loadSequenceMetadata() explicitly.
  explicit DataLoader(std::string seq, const DatasetPaths& paths);

  DataLoader(const DataLoader& loader) = delete;
  DataLoader& operator=(const DataLoader& loader) = delete;
  DataLoader(DataLoader&& loader) = default;
  DataLoader& operator=(DataLoader&& loader) = default;

  ~DataLoader() = default;

  /// @brief Parse and validate sequence metadata.
  /// @details This function:
  /// - Parses `times.txt`
  /// - Enumerates and sorts velodyne `.bin` files
  /// - Validates alignment between timestamps and scans
  /// @return true if metadata was loaded successfully, false otherwise
  bool loadSequenceMetadata();

  /// @brief Access loaded sequence metadata.
  /// @pre loadSequenceMetadata() must have been called successfully.
  /// @return Const reference to sequence metadata.
  const std::optional<data_types::SequenceMetadata>& metadata() const noexcept;

  /// @brief Load a single LiDAR scan by index.
  /// @details This function:
  /// - Loads exactly one scan from disk
  /// - Reads the corresponding `.bin` file
  /// - Parses point data into `PointXYZ_I`
  /// - Associates the correct timestamp and index
  /// @param index Scan index within the sequence
  /// @pre loadSequenceMetadata() must have been called successfully.
  /// @return LidarScan if index is valid and load succeeds, std::nullopt otherwise
  std::optional<data_types::LidarScan> loadLidarScan(uint32_t index) const;

 private:
  /// @brief helper method to parse times (in seconds) from the times.txt
  /// @param times_file_path file path for the times.txt file that contains the timestamps for
  /// various frames
  /// @param out_times parsed timestamps vector
  /// @return returns true if the parsing of the timestamps from the file is successful, false
  /// otherwise
  bool parseTimes(const std::filesystem::path& times_file_path,
                  std::vector<data_types::Timestamp>& out_times) const;

  std::string seq_id_;  ///< Sequence identifier (e.g. "00")
  DatasetPaths paths_;  ///< Dataset root paths (configuration)
  std::optional<data_types::SequenceMetadata> seq_metadata_;  ///< Parsed sequence metadata
};
}  // namespace slam_stack::data_loader