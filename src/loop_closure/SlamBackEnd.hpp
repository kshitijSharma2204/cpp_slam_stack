/**
 * @file SlamBackEnd.hpp
 * @author Kshitij Sharma
 * @brief Runs loop detection and pose-graph optimization over a finished drive.
 * @version 0.1
 * @date 2026-12-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstddef>
#include <optional>
#include <sophus/se3.hpp>
#include <vector>

#include "loop_closure/LoopDetector.hpp"
#include "mapping/KeyframeStore.hpp"

namespace slam_stack::loop_closure {

/// @brief Loop-closed poses, with counts and timing for reporting.
struct SlamResult {
  std::vector<Sophus::SE3d> trajectory;      ///< Corrected pose of every scan.
  std::vector<Sophus::SE3d> keyframe_poses;  ///< Corrected pose of every keyframe.
  std::size_t loops_verified{0};             ///< Loops that passed ICP verification.
  std::vector<Loop> loops;                   ///< Loops the optimizer still trusts.
  double detection_seconds{0.0};             ///< Time spent finding and verifying loops.
  double optimization_seconds{0.0};          ///< Time spent optimizing the pose graph.
};

/// @brief Detect loops and correct the trajectory. With no loops, poses come back unchanged.
/// @return nullopt if there are too few keyframes or optimization fails.
std::optional<SlamResult> closeLoops(const std::vector<Sophus::SE3d>& trajectory,
                                     const std::vector<mapping::Keyframe>& keyframes);

}  // namespace slam_stack::loop_closure
