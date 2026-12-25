/**
 * @file TrajectoryCorrection.hpp
 * @author Kshitij Sharma
 * @brief Connects keyframes and the full trajectory to the pose graph.
 * @version 0.1
 * @date 2026-12-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <optional>
#include <sophus/se3.hpp>
#include <vector>

#include "mapping/KeyframeStore.hpp"
#include "pose_graph/PoseGraph.hpp"

namespace slam_stack::pose_graph {

/// @brief Graph with one node per keyframe and an odometry edge between neighbors; node i
/// corresponds to keyframes[i]. Loop edges are left for the caller to add.
PoseGraph buildOdometryGraph(const std::vector<mapping::Keyframe>& keyframes,
                             const EdgeNoise& noise);

/// @brief Carry optimized keyframe poses over to every scan. Each scan keeps its odometry
/// motion relative to the latest keyframe at or before it.
/// @return nullopt if sizes disagree, keyframes are empty or not in increasing order, or an
/// index lies outside the trajectory.
std::optional<std::vector<Sophus::SE3d>> correctTrajectory(
    const std::vector<Sophus::SE3d>& trajectory, const std::vector<mapping::Keyframe>& keyframes,
    const std::vector<Sophus::SE3d>& optimized_keyframe_poses);

}  // namespace slam_stack::pose_graph
