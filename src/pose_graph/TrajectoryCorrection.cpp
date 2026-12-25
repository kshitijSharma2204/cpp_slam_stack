#include "pose_graph/TrajectoryCorrection.hpp"

#include <cstddef>

namespace slam_stack::pose_graph {

PoseGraph buildOdometryGraph(const std::vector<mapping::Keyframe>& keyframes,
                             const EdgeNoise& noise) {
  PoseGraph graph;
  for (std::size_t i = 0; i < keyframes.size(); ++i) {
    graph.addNode(keyframes[i].pose);
    if (i > 0) {
      graph.addOdometryEdge(i - 1, i, keyframes[i - 1].pose.inverse() * keyframes[i].pose, noise);
    }
  }
  return graph;
}

std::optional<std::vector<Sophus::SE3d>> correctTrajectory(
    const std::vector<Sophus::SE3d>& trajectory, const std::vector<mapping::Keyframe>& keyframes,
    const std::vector<Sophus::SE3d>& optimized_keyframe_poses) {
  if (keyframes.empty() || keyframes.size() != optimized_keyframe_poses.size() ||
      keyframes.back().trajectory_index >= trajectory.size()) {
    return std::nullopt;
  }
  for (std::size_t k = 1; k < keyframes.size(); ++k) {
    if (keyframes[k].trajectory_index <= keyframes[k - 1].trajectory_index) {
      return std::nullopt;
    }
  }

  std::vector<Sophus::SE3d> corrected;
  corrected.reserve(trajectory.size());
  std::size_t k = 0;
  for (std::size_t i = 0; i < trajectory.size(); ++i) {
    while (k + 1 < keyframes.size() && keyframes[k + 1].trajectory_index <= i) {
      ++k;
    }
    corrected.push_back(optimized_keyframe_poses[k] * keyframes[k].pose.inverse() * trajectory[i]);
  }
  return corrected;
}

}  // namespace slam_stack::pose_graph
