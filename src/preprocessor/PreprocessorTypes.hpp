/**
 * @file PreprocessorTypes.hpp
 * @author Kshitij Sharma
 * @brief Shared types for preprocessor configuration and per-filter statistics.
 * @version 0.1
 * @date 2026-04-21
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstddef>

namespace slam_stack::preprocessor {

/// @brief Per-filter point counts from one Preprocessor::preprocess() call.
struct PreprocessingStats {
  std::size_t points_in{0};              ///< Points before any filter ran.
  std::size_t invalids_rejected{0};      ///< Points dropped by rejectInvalid().
  std::size_t out_of_range_rejected{0};  ///< Points dropped by filterRange().
  std::size_t downsampled_to{0};         ///< Points remaining after voxelDownsample().
};

/// @brief Runtime configuration for Preprocessor
struct PreprocessorParams {
  /// @brief Builds the parameters from the range, voxel, and filter-enable settings
  /// below (see their own comments for what each one does).
  PreprocessorParams(float min_r, float max_r, float vox_size, bool reject_invalid,
                     bool reject_out_of_range, bool enable_downsampling)
      : min_range{min_r},
        max_range{max_r},
        voxel_size{vox_size},
        enable_reject_invalid_filter{reject_invalid},
        enable_reject_out_of_range_filter{reject_out_of_range},
        enable_downsampling_filter{enable_downsampling} {}

  float min_range{0.0f};   ///< Points closer than this are dropped by filterRange().
  float max_range{0.0f};   ///< Points farther than this are dropped by filterRange().
  float voxel_size{0.0f};  ///< Voxel edge length used by voxelDownsample().
  bool enable_reject_invalid_filter{true};        ///< Toggles rejectInvalid().
  bool enable_reject_out_of_range_filter{true};   ///< Toggles filterRange().
  bool enable_downsampling_filter{true};          ///< Toggles voxelDownsample().
};
}  // namespace slam_stack::preprocessor