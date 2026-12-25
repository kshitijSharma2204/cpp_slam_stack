#include "mapping/KeyframeStore.hpp"

#include <numbers>
#include <utility>

#include "odometry/PointUtils.hpp"

namespace slam_stack::mapping {

KeyframeStore::KeyframeStore(const KeyframeParams& params)
    : params_{params}, downsampler_{params.voxel_size} {}

bool KeyframeStore::isFarEnough(const Sophus::SE3d& pose) const {
  const Sophus::SE3d motion = keyframes_.back().pose.inverse() * pose;
  const double rotation_deg = motion.so3().log().norm() * 180.0 / std::numbers::pi;
  return motion.translation().norm() >= params_.min_translation_m ||
         rotation_deg >= params_.min_rotation_deg;
}

bool KeyframeStore::maybeAdd(std::size_t trajectory_index, const Sophus::SE3d& pose,
                             const std::vector<data_types::PointXYZ_I>& world_points) {
  if (!keyframes_.empty() && !isFarEnough(pose)) {
    return false;
  }

  const Sophus::SE3d sensor_from_world = pose.inverse();
  std::vector<data_types::PointXYZ_I> sensor_points;
  sensor_points.reserve(world_points.size());
  for (const auto& point : world_points) {
    sensor_points.push_back(odometry::transformPoint(point, sensor_from_world));
  }

  auto thinned = downsampler_.downsample(sensor_points);
  thinned.shrink_to_fit();
  keyframes_.push_back(Keyframe{trajectory_index, pose, std::move(thinned)});
  return true;
}

const std::vector<Keyframe>& KeyframeStore::keyframes() const { return keyframes_; }

}  // namespace slam_stack::mapping
