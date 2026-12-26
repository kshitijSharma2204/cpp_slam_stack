/**
 * @file ScanContext.hpp
 * @author Kshitij Sharma
 * @brief Scan Context place descriptor (Kim and Kim, IROS 2018): max height on a polar grid.
 * @version 0.1
 * @date 2026-12-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <Eigen/Core>
#include <vector>

#include "kitti/DataTypes.hpp"

namespace slam_stack::loop_closure {

inline constexpr int kRings = 20;              ///< Radial bins.
inline constexpr int kSectors = 60;            ///< Azimuth bins, 6 degrees each.
inline constexpr double kMaxRadius = 80.0;     ///< Points beyond this are ignored (m).
inline constexpr double kHeightOffset = 2.0;   ///< Added to z so the ground is near zero (m).

/// @brief Descriptor of one scan. Rotating the sensor shifts the columns.
struct ScanContext {
  Eigen::Matrix<double, kRings, kSectors> heights;  ///< Max height per bin, 0 if empty.
  Eigen::Matrix<double, kRings, 1> ring_key;  ///< Occupied fraction per ring; ignores yaw.
};

/// @brief Similarity of two descriptors at their best alignment.
struct ScanContextMatch {
  double distance{1.0};  ///< Mean column cosine distance, 0 = identical, 1 = unrelated.
  double yaw_rad{0.0};   ///< Yaw of reference_from_query, quantized to one sector.
};

/// @brief Describe a sensor-frame scan.
ScanContext describeScan(const std::vector<data_types::PointXYZ_I>& points);

/// @brief Compare two descriptors over every column shift.
ScanContextMatch matchScanContexts(const ScanContext& reference, const ScanContext& query);

}  // namespace slam_stack::loop_closure
