#include "odometry/Odometry.hpp"

#include "Eigen/Core"
#include "Eigen/Geometry"
#include "kitti/DataTypes.hpp"
#include "odometry/PointUtils.hpp"
#include "odometry/VoxelDownsample.hpp"
#include "odometry/VoxelMap.hpp"
#include "sophus/se3.hpp"

namespace slam_stack::odometry {

namespace {
constexpr int kMaxIterations = 500;
constexpr double kConvergenceCriterion = 1e-4;
}  // namespace

using point_pair =
    std::pair<slam_stack::data_types::PointXYZ_I, slam_stack::data_types::PointXYZ_I>;

std::vector<point_pair> findCorrespondences(
    const std::vector<slam_stack::data_types::PointXYZ_I>& src_pts,
    slam_stack::odometry::VoxelMap& map, float curr_thresh) {
  std::vector<point_pair> correspondences;

  for (const auto& pt : src_pts) {
    auto match_pt = map.getNearestNeighbor(pt);
    if (match_pt.has_value()) {
      const float dist = std::sqrt(getSquaredDistance(pt, match_pt.value()));
      if (dist <= curr_thresh) {
        correspondences.push_back(std::make_pair(pt, match_pt.value()));
      }
    }
  }
  return correspondences;
}

Sophus::SE3d solveGaussNewton(const std::vector<point_pair>& correspondences, double kappa) {
  Sophus::Matrix6d H = Sophus::Matrix6d::Zero();
  Sophus::Vector6d b = Sophus::Vector6d::Zero();

  for (const auto& [source, target] : correspondences) {
    Eigen::Vector3d source_vec = toEigenVector3d(source);
    Eigen::Vector3d target_vec = toEigenVector3d(target);
    Eigen::Vector3d r = source_vec - target_vec;
    double e_squared = r.squaredNorm();

    double w = kappa / std::pow((kappa + e_squared), 2);

    Sophus::Matrix<double, 3, 6> J;
    J << Sophus::Matrix3d::Identity(), -Sophus::SO3d::hat(source_vec);

    H += w * J.transpose() * J;
    b += w * J.transpose() * r;
  }

  Sophus::Vector6d xi = H.ldlt().solve(-b);
  return Sophus::SE3d::exp(xi);
}

std::vector<slam_stack::data_types::PointXYZ_I> transformPoints(
    const std::vector<slam_stack::data_types::PointXYZ_I>& points,
    const Sophus::SE3d& transform) {
  std::vector<slam_stack::data_types::PointXYZ_I> transformed;
  transformed.reserve(points.size());
  for (const auto& point : points) {
    transformed.push_back(transformPoint(point, transform));
  }
  return transformed;
}

Sophus::SE3d alignPointsToMap(const std::vector<slam_stack::data_types::PointXYZ_I>& frame,
                              slam_stack::odometry::VoxelMap& map,
                              const Sophus::SE3d& initial_guess, double max_correspondence_dist,
                              double kappa) {
  auto source = transformPoints(frame, initial_guess);
  Sophus::SE3d T_icp;

  for (int i = 0; i < kMaxIterations; ++i) {
    auto correspondences =
        findCorrespondences(source, map, static_cast<float>(max_correspondence_dist));
    Sophus::SE3d delta = solveGaussNewton(correspondences, kappa);
    source = transformPoints(source, delta);
    T_icp = delta * T_icp;
    if (delta.log().norm() < kConvergenceCriterion) {
      break;
    }
  }
  return T_icp * initial_guess;
}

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

    const double kappa = threshold_.getThreshold();
    const double max_correspondence_dist = 3.0 * kappa;

    final_pose =
        alignPointsToMap(source_points, map_, predicted_pose, max_correspondence_dist, kappa);

    const Sophus::SE3d model_deviation = predicted_pose.inverse() * final_pose;
    threshold_.update(computeModelError(model_deviation, max_range_));
  }

  map_.insert(transformPoints(map_points, final_pose));
  const Eigen::Vector3d& translation = final_pose.translation();
  map_.removeFarVoxels(slam_stack::data_types::PointXYZ_I{
      static_cast<float>(translation.x()), static_cast<float>(translation.y()),
      static_cast<float>(translation.z()), 0.0f});

  this->second_last_pose_ = this->last_pose_;
  this->last_pose_ = final_pose;
}

Sophus::SE3d Odometry::getCurrentPose() const { return this->last_pose_; }

}  // namespace slam_stack::odometry