/**
 * @file LoopDetector.hpp
 * @author Kshitij Sharma
 * @brief Finds and geometrically verifies revisited places among keyframes.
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

#include "mapping/KeyframeStore.hpp"

namespace slam_stack::loop_closure {

/// @brief Search and acceptance settings.
struct LoopDetectorParams {
  double min_travel_m{100.0};       ///< Path length that must separate the two visits.
  std::size_t ring_key_candidates{25};  ///< Shortlist size taken by ring-key distance.
  double max_descriptor_distance{0.35};  ///< Scan Context distance needed to try ICP.
  std::size_t submap_half_width{5};  ///< Keyframes on each side merged into the ICP target.
  double min_overlap{0.7};           ///< Fraction of structure points ICP must explain.
  double max_rmse_m{0.3};            ///< Residual allowed over those explained points.
};

/// @brief A revisit, with `to` being the later keyframe.
struct Loop {
  std::size_t from{0};            ///< Earlier keyframe index.
  std::size_t to{0};              ///< Later keyframe index.
  Sophus::SE3d from_T_to;         ///< Relative pose measured by ICP.
  double descriptor_distance{0};  ///< Scan Context distance.
  double overlap{0};              ///< Fraction of structure points matched.
  double rmse_m{0};               ///< Residual over matched structure points.
};

/// @brief For each keyframe, the most similar earlier place, before geometric verification.
/// from_T_to holds only the descriptor's yaw estimate.
std::vector<Loop> findLoopCandidates(const std::vector<mapping::Keyframe>& keyframes,
                                     const LoopDetectorParams& params);

/// @brief Refine a candidate with ICP and measure its fit, without judging it.
Loop registerLoop(const std::vector<mapping::Keyframe>& keyframes, const Loop& candidate,
                  const LoopDetectorParams& params);

/// @brief Whether a registered loop fits well enough to use.
bool isAccepted(const Loop& loop, const LoopDetectorParams& params);

/// @brief Full detection: candidates, ICP, acceptance.
std::vector<Loop> detectLoops(const std::vector<mapping::Keyframe>& keyframes,
                              const LoopDetectorParams& params = {});

}  // namespace slam_stack::loop_closure
