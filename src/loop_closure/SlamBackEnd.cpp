#include "loop_closure/SlamBackEnd.hpp"

#include <chrono>
#include <utility>

#include "pose_graph/TrajectoryCorrection.hpp"

namespace slam_stack::loop_closure {

namespace {
// ICP between two visits is less certain than odometry between adjacent keyframes.
constexpr pose_graph::EdgeNoise kLoopNoise{0.1, 0.005};
constexpr double kTrustedWeight = 0.5;  // Robust weight, from 0 (rejected) to 1.
}  // namespace

std::optional<SlamResult> closeLoops(const std::vector<Sophus::SE3d>& trajectory,
                                     const std::vector<mapping::Keyframe>& keyframes) {
  const auto start = std::chrono::steady_clock::now();
  const auto loops = detectLoops(keyframes);
  const auto detected = std::chrono::steady_clock::now();

  auto graph = pose_graph::buildOdometryGraph(keyframes, {});
  for (const auto& loop : loops) {
    if (!graph.addLoopEdge(loop.from, loop.to, loop.from_T_to, kLoopNoise)) {
      return std::nullopt;
    }
  }
  const auto optimization = graph.optimize();
  const auto optimized = std::chrono::steady_clock::now();
  if (!optimization.success) {
    return std::nullopt;
  }

  auto corrected = pose_graph::correctTrajectory(trajectory, keyframes, graph.poses());
  if (!corrected) {
    return std::nullopt;
  }

  SlamResult result;
  result.trajectory = std::move(*corrected);
  result.keyframe_poses = graph.poses();
  result.loops_verified = loops.size();
  for (std::size_t i = 0; i < loops.size(); ++i) {
    if (optimization.loop_weights[i] > kTrustedWeight) {
      result.loops.push_back(loops[i]);
    }
  }
  result.detection_seconds = std::chrono::duration<double>(detected - start).count();
  result.optimization_seconds = std::chrono::duration<double>(optimized - detected).count();
  return result;
}

}  // namespace slam_stack::loop_closure
