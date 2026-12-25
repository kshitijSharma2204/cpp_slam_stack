#include "loop_closure/LoopDetector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include "loop_closure/ScanContext.hpp"
#include "odometry/PointUtils.hpp"
#include "odometry/Registration.hpp"
#include "odometry/VoxelMap.hpp"

namespace slam_stack::loop_closure {

namespace {

// Scan Context gives yaw but no translation, so ICP must bridge a lane's width or more. The
// voxel size bounds the search radius; the cap keeps all of a thinned submap's points.
constexpr float kTargetVoxelSize = 4.0f;
constexpr int kTargetPointsPerVoxel = 200;
constexpr int kMaxIcpIterations = 60;

/// @brief One ICP pass; later passes tighten both values.
struct IcpStage {
  double gate_m;    ///< Maximum correspondence distance.
  double kappa_m2;  ///< Robust kernel scale.
};
constexpr std::array<IcpStage, 3> kIcpStages{{{4.0, 4.0}, {2.0, 1.0}, {1.0, 0.1}}};

// Ground lines up at any two places, so only points clearly above it count as evidence.
constexpr float kMinStructureHeight = -1.0f;  // Sensor frame; the road is near -1.7 m.
constexpr float kInlierDistance = 0.5f;
constexpr std::size_t kMinStructurePoints = 100;

std::vector<double> pathLengths(const std::vector<mapping::Keyframe>& keyframes) {
  std::vector<double> lengths(keyframes.size(), 0.0);
  for (std::size_t i = 1; i < keyframes.size(); ++i) {
    lengths[i] = lengths[i - 1] + (keyframes[i].pose.translation() -
                                   keyframes[i - 1].pose.translation()).norm();
  }
  return lengths;
}

}  // namespace

std::vector<Loop> findLoopCandidates(const std::vector<mapping::Keyframe>& keyframes,
                                     const LoopDetectorParams& params) {
  std::vector<ScanContext> contexts;
  contexts.reserve(keyframes.size());
  for (const auto& keyframe : keyframes) {
    contexts.push_back(describeScan(keyframe.points));
  }
  const std::vector<double> path = pathLengths(keyframes);

  std::vector<Loop> candidates;
  std::size_t searchable = 0;  // Keyframes far enough back along the path.
  for (std::size_t i = 0; i < keyframes.size(); ++i) {
    while (searchable < i && path[i] - path[searchable] >= params.min_travel_m) {
      ++searchable;
    }

    std::vector<std::pair<double, std::size_t>> shortlist;
    shortlist.reserve(searchable);
    for (std::size_t j = 0; j < searchable; ++j) {
      shortlist.emplace_back((contexts[j].ring_key - contexts[i].ring_key).squaredNorm(), j);
    }
    const std::size_t kept = std::min(params.ring_key_candidates, shortlist.size());
    std::partial_sort(shortlist.begin(), shortlist.begin() + static_cast<std::ptrdiff_t>(kept),
                      shortlist.end());

    std::optional<Loop> best;
    for (std::size_t c = 0; c < kept; ++c) {
      const std::size_t j = shortlist[c].second;
      const ScanContextMatch match = matchScanContexts(contexts[j], contexts[i]);
      if (match.distance <= params.max_descriptor_distance &&
          (!best || match.distance < best->descriptor_distance)) {
        best = Loop{j, i, Sophus::SE3d::rotZ(match.yaw_rad), match.distance, 0.0, 0.0};
      }
    }
    if (best) {
      candidates.push_back(*best);
    }
  }
  return candidates;
}

Loop registerLoop(const std::vector<mapping::Keyframe>& keyframes, const Loop& candidate,
                  const LoopDetectorParams& params) {
  // Odometry is accurate over a few keyframes, so neighbors give ICP a denser target.
  odometry::VoxelMap target(kTargetVoxelSize, std::numeric_limits<float>::max(),
                            kTargetPointsPerVoxel);
  const std::size_t first =
      candidate.from - std::min(candidate.from, params.submap_half_width);
  const std::size_t last =
      std::min(candidate.from + params.submap_half_width, keyframes.size() - 1);
  const Sophus::SE3d from_T_world = keyframes[candidate.from].pose.inverse();
  for (std::size_t k = first; k <= last; ++k) {
    target.insert(odometry::transformPoints(keyframes[k].points, from_T_world * keyframes[k].pose));
  }

  Loop loop = candidate;
  const auto& source = keyframes[candidate.to].points;
  for (const IcpStage& stage : kIcpStages) {
    loop.from_T_to = odometry::alignPointsToMap(source, target, loop.from_T_to, stage.gate_m,
                                                stage.kappa_m2, kMaxIcpIterations)
                         .pose;
  }

  std::size_t structure = 0;
  std::size_t matched = 0;
  double squared_sum = 0.0;
  for (const auto& point : source) {
    if (point.z < kMinStructureHeight) {
      continue;
    }
    ++structure;
    const auto aligned = odometry::transformPoint(point, loop.from_T_to);
    const auto nearest = target.getNearestNeighbor(aligned);
    if (nearest) {
      const float squared = odometry::getSquaredDistance(aligned, *nearest);
      if (squared <= kInlierDistance * kInlierDistance) {
        ++matched;
        squared_sum += squared;
      }
    }
  }
  loop.overlap = structure >= kMinStructurePoints
                     ? static_cast<double>(matched) / static_cast<double>(structure)
                     : 0.0;
  loop.rmse_m = matched > 0 ? std::sqrt(squared_sum / static_cast<double>(matched)) : 0.0;
  return loop;
}

bool isAccepted(const Loop& loop, const LoopDetectorParams& params) {
  return loop.from_T_to.matrix().allFinite() && loop.overlap >= params.min_overlap &&
         loop.rmse_m <= params.max_rmse_m;
}

std::vector<Loop> detectLoops(const std::vector<mapping::Keyframe>& keyframes,
                              const LoopDetectorParams& params) {
  std::vector<Loop> loops;
  for (const Loop& candidate : findLoopCandidates(keyframes, params)) {
    const Loop loop = registerLoop(keyframes, candidate, params);
    if (isAccepted(loop, params)) {
      loops.push_back(loop);
    }
  }
  return loops;
}

}  // namespace slam_stack::loop_closure
