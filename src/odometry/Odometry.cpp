#include "odometry/Odometry.hpp"

#include <cmath>
#include <iostream>

#include "Eigen/Core"
#include "Eigen/Geometry"
#include "kitti/DataTypes.hpp"
#include "odometry/Registration.hpp"
#include "odometry/VoxelDownsample.hpp"
#include "odometry/VoxelMap.hpp"
#include "sophus/se3.hpp"

namespace slam_stack::odometry {

/// @brief Combined rotation+translation deviation, for AdaptiveThreshold::update().
float computeModelError(const Sophus::SE3d& deviation, float max_range) {
  const double theta = Eigen::AngleAxisd(deviation.rotationMatrix()).angle();
  const double delta_rot = 2.0 * max_range * std::sin(theta / 2.0);
  const double delta_trans = deviation.translation().norm();
  return static_cast<float>(delta_trans + delta_rot);
}

Odometry::Odometry(float voxel_size, float max_range, float min_threshold)
    : map_{voxel_size * kMapVoxelScale, max_range},
      threshold_{min_threshold},
      map_downsampler_{voxel_size * kMapVoxelScale},
      registration_downsampler_{voxel_size * kRegistrationVoxelScale},
      max_range_{max_range} {}

void Odometry::processScan(slam_stack::data_types::LidarScan scan) {
  this->scan_count_++;
  auto map_points = map_downsampler_.downsample(scan.points);
  auto source_points = registration_downsampler_.downsample(map_points);

  Sophus::SE3d final_pose;
  if (this->scan_count_ == 1) {
    final_pose = Sophus::SE3d();
  } else {
    Sophus::SE3d predicted_pose;
    if (this->scan_count_ == 2) {
      predicted_pose = this->last_pose_;
    } else {
      Sophus::SE3d relative_motion = this->second_last_pose_.inverse() * last_pose_;
      predicted_pose = this->last_pose_ * relative_motion;
    }

    // getThreshold() is already 3 sigma, so it is the correspondence gate as is.
    const double max_correspondence_dist = threshold_.getThreshold();
    const double kappa = max_correspondence_dist;

    const RegistrationResult registration =
        alignPointsToMap(source_points, map_, predicted_pose, max_correspondence_dist, kappa);
    if (!registration.converged) {
      std::cerr << "[Odometry] warning: ICP did not converge on scan " << scan_count_ << "\n";
    }
    final_pose = registration.pose;

    const Sophus::SE3d model_deviation = predicted_pose.inverse() * final_pose;
    threshold_.update(computeModelError(model_deviation, max_range_));
  }

  this->last_map_points_ = transformPoints(map_points, final_pose);
  map_.insert(this->last_map_points_);
  const Eigen::Vector3d& translation = final_pose.translation();
  map_.removeFarVoxels(slam_stack::data_types::PointXYZ_I{
      static_cast<float>(translation.x()), static_cast<float>(translation.y()),
      static_cast<float>(translation.z()), 0.0f});

  this->second_last_pose_ = this->last_pose_;
  this->last_pose_ = final_pose;
}

Sophus::SE3d Odometry::getCurrentPose() const { return this->last_pose_; }

const std::vector<slam_stack::data_types::PointXYZ_I>& Odometry::getLastMapPoints() const {
  return this->last_map_points_;
}

}  // namespace slam_stack::odometry