/**
 * @file Preprocessor.hpp
 * @author Kshitij Sharma
 * @brief LiDAR point cloud preprocessing: invalid rejection, range filtering, and voxel
 * downsampling.
 * @version 0.1
 * @date 2026-04-21
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include "PreprocessorTypes.hpp"
#include "kitti/DataTypes.hpp"

namespace slam_stack::preprocessor {

/// @brief Filters a LiDAR scan by running invalid rejection, range filtering, and voxel
/// downsampling in sequence. Owned and called exclusively by Consumer - not thread-safe.
class Preprocessor {
 public:
  /// @brief Construct a Preprocessor with fixed configuration.
  /// @param params Filter thresholds and enable flags. Immutable after construction.
  explicit Preprocessor(const PreprocessorParams& params) : params_{params} {}

  Preprocessor(const Preprocessor& params) = delete;
  Preprocessor& operator=(const Preprocessor&) = delete;
  Preprocessor(Preprocessor&&) = delete;
  Preprocessor& operator=(Preprocessor&&) = delete;

  /// @brief Run the full filter chain on a scan.
  /// @details Runs Invalid -> Range -> Downsample in order. Resets stats_ at the start of each
  /// call.
  /// @param scan Input scan. Taken by value - caller transfers ownership.
  /// @return Filtered scan with surviving points.
  slam_stack::data_types::LidarScan preprocess(slam_stack::data_types::LidarScan scan) noexcept;

  /// @brief Return a snapshot of stats from the most recent preprocess() call.
  /// @return Per-filter rejection counts from the last call.
  PreprocessingStats stats() const;

 private:
  /// @brief Remove points with NaN, inf, or zero-range coordinates.
  /// @param scan Scan to filter in-place. Updates stats_.invalids_rejected.
  void rejectInvalid(slam_stack::data_types::LidarScan& scan);

  /// @brief Remove points outside [min_range, max_range].
  /// @param scan Scan to filter in-place. Updates stats_.out_of_range_rejected.
  void filterRange(slam_stack::data_types::LidarScan& scan);

  /// @brief Downsample using a voxel grid. Keeps one centroid point per occupied voxel.
  /// @param scan Scan to downsample in-place. Updates stats_.downsampled_to.
  void voxelDownsample(slam_stack::data_types::LidarScan& scan);

  PreprocessorParams params_;  ///< Filter configuration set at construction, immutable.
  PreprocessingStats stats_;   ///< Stats snapshot from the most recent preprocess() call.
};
}  // namespace slam_stack::preprocessor