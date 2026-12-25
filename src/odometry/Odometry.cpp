#include "odometry/Odometry.hpp"

#include <algorithm>
#include <condition_variable>
#include <functional>
#include <iostream>
#include <mutex>
#include <thread>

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

/// @brief Hardware concurrency, floored at 1.
unsigned int hardwareThreadCount() { return std::max(1u, std::thread::hardware_concurrency()); }

/// @brief A fixed, reused worker pool, since spawning fresh threads every Gauss-Newton
/// iteration would add real OS overhead. Only runs one repeated fork-join task pattern.
class ThreadPool {
 public:
  explicit ThreadPool(unsigned int num_threads) : num_threads_{num_threads} {
    workers_.reserve(num_threads_);
    for (unsigned int t = 0; t < num_threads_; ++t) {
      workers_.emplace_back([this, t]() { workerLoop(t); });
    }
  }

  ThreadPool(const ThreadPool&) = delete;
  ThreadPool& operator=(const ThreadPool&) = delete;

  ~ThreadPool() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    wake_cv_.notify_all();
    for (auto& worker : workers_) {
      worker.join();
    }
  }

  unsigned int numThreads() const { return num_threads_; }

  /// @brief Run task(thread_idx) on every worker thread; blocks until all finish.
  void runOnAll(const std::function<void(unsigned int)>& task) {
    std::unique_lock<std::mutex> lock(mutex_);
    task_ = &task;
    pending_ = num_threads_;
    ++generation_;
    wake_cv_.notify_all();
    done_cv_.wait(lock, [this]() { return pending_ == 0; });
    task_ = nullptr;
  }

 private:
  void workerLoop(unsigned int thread_idx) {
    std::size_t seen_generation = 0;
    while (true) {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_cv_.wait(lock, [this, seen_generation]() {
        return stop_ || generation_ != seen_generation;
      });
      if (stop_) {
        return;
      }
      seen_generation = generation_;
      const std::function<void(unsigned int)>* task = task_;
      lock.unlock();

      (*task)(thread_idx);

      lock.lock();
      --pending_;
      if (pending_ == 0) {
        done_cv_.notify_one();
      }
    }
  }

  unsigned int num_threads_;
  std::vector<std::thread> workers_;
  std::mutex mutex_;
  std::condition_variable wake_cv_;
  std::condition_variable done_cv_;
  std::size_t generation_{0};
  unsigned int pending_{0};
  const std::function<void(unsigned int)>* task_{nullptr};
  bool stop_{false};
};

ThreadPool& registrationThreadPool() {
  static ThreadPool pool(hardwareThreadCount());
  return pool;
}
}  // namespace

using point_pair =
    std::pair<slam_stack::data_types::PointXYZ_I, slam_stack::data_types::PointXYZ_I>;

/// @brief Nearest-neighbor point pairs within curr_thresh, computed across the thread pool.
std::vector<point_pair> findCorrespondences(
    const std::vector<slam_stack::data_types::PointXYZ_I>& src_pts,
    slam_stack::odometry::VoxelMap& map, float curr_thresh) {
  ThreadPool& pool = registrationThreadPool();
  const unsigned int num_threads = pool.numThreads();

  // Each thread writes only to its own slot, so no locking is needed here; concurrent
  // reads of the map are safe since nothing inserts until registration converges.
  std::vector<std::vector<point_pair>> partial_results(num_threads);

  pool.runOnAll([&](unsigned int t) {
    auto& local = partial_results[t];
    for (std::size_t i = t; i < src_pts.size(); i += num_threads) {
      const auto& pt = src_pts[i];
      auto match_pt = map.getNearestNeighbor(pt);
      if (match_pt.has_value()) {
        const float dist = std::sqrt(getSquaredDistance(pt, match_pt.value()));
        if (dist <= curr_thresh) {
          local.emplace_back(pt, match_pt.value());
        }
      }
    }
  });

  std::vector<point_pair> correspondences;
  for (const auto& local : partial_results) {
    correspondences.insert(correspondences.end(), local.begin(), local.end());
  }
  return correspondences;
}

/// @brief One robust Gauss-Newton step from point-to-point correspondences.
Sophus::SE3d solveGaussNewton(const std::vector<point_pair>& correspondences, double kappa) {
  ThreadPool& pool = registrationThreadPool();
  const unsigned int num_threads = pool.numThreads();

  std::vector<Sophus::Matrix6d> partial_H(num_threads, Sophus::Matrix6d::Zero());
  std::vector<Sophus::Vector6d> partial_b(num_threads, Sophus::Vector6d::Zero());

  pool.runOnAll([&](unsigned int t) {
    Sophus::Matrix6d& H = partial_H[t];
    Sophus::Vector6d& b = partial_b[t];
    for (std::size_t i = t; i < correspondences.size(); i += num_threads) {
      const auto& [source, target] = correspondences[i];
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
  });

  Sophus::Matrix6d H = Sophus::Matrix6d::Zero();
  Sophus::Vector6d b = Sophus::Vector6d::Zero();
  for (unsigned int t = 0; t < num_threads; ++t) {
    H += partial_H[t];
    b += partial_b[t];
  }

  Sophus::Vector6d xi = H.ldlt().solve(-b);
  return Sophus::SE3d::exp(xi);
}

/// @brief Applies transform to every point, preserving intensity.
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

/// @brief Iterative point-to-map ICP from initial_guess until convergence or kMaxIterations.
Sophus::SE3d alignPointsToMap(const std::vector<slam_stack::data_types::PointXYZ_I>& frame,
                              slam_stack::odometry::VoxelMap& map,
                              const Sophus::SE3d& initial_guess, double max_correspondence_dist,
                              double kappa) {
  auto source = transformPoints(frame, initial_guess);
  Sophus::SE3d T_icp;
  bool converged = false;

  for (int i = 0; i < kMaxIterations; ++i) {
    auto correspondences =
        findCorrespondences(source, map, static_cast<float>(max_correspondence_dist));
    Sophus::SE3d delta = solveGaussNewton(correspondences, kappa);
    source = transformPoints(source, delta);
    T_icp = delta * T_icp;
    if (delta.log().norm() < kConvergenceCriterion) {
      converged = true;
      break;
    }
  }
  if (!converged) {
    std::cerr << "[Odometry] warning: hit kMaxIterations (" << kMaxIterations
              << ") without converging on this scan\n";
  }
  return T_icp * initial_guess;
}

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

    final_pose =
        alignPointsToMap(source_points, map_, predicted_pose, max_correspondence_dist, kappa);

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