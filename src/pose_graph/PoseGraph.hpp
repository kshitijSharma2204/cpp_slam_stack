/**
 * @file PoseGraph.hpp
 * @author Kshitij Sharma
 * @brief SE(3) pose graph with outlier-robust loop edges, solved by sparse Levenberg-Marquardt.
 * @version 0.1
 * @date 2026-12-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <sophus/se3.hpp>
#include <vector>

namespace slam_stack::pose_graph {

/// @brief Standard deviations of a relative-pose measurement, isotropic per block.
struct EdgeNoise {
  double translation_m{0.05};  ///< Per-axis translation sigma, in meters.
  double rotation_rad{0.002};  ///< Per-axis rotation sigma, in radians.
};

/// @brief Solver limits and the outlier threshold for loop edges.
struct OptimizerParams {
  int max_iterations{50};  ///< Levenberg-Marquardt steps allowed per robust stage.
  double relative_cost_tolerance{1e-8};  ///< Stop a stage once cost improves less than this.
  /// Squared normalized residual beyond which a loop counts as an outlier. Default is the
  /// 99% chi-square quantile for 6 degrees of freedom.
  double loop_outlier_chi2{16.81};
};

/// @brief Outcome of one optimize() call.
struct OptimizationResult {
  bool success{false};       ///< False if the graph was invalid or could not be solved.
  int iterations{0};         ///< Total accepted steps over all robust stages.
  double initial_cost{0.0};  ///< Weighted squared error at the start, all loops trusted.
  double final_cost{0.0};    ///< Weighted squared error at the end, with final loop weights.
  std::vector<double> loop_weights;  ///< One per loop edge, 1 = trusted, 0 = rejected.
};

/// @brief Pose graph over world_from_sensor poses. The first node is held fixed.
///
/// Odometry edges are always trusted. Loop edges use graduated non-convexity with a
/// Geman-McClure loss: all loops start out trusted, and the loss is tightened in stages.
/// A plain robust loss would instead reject correct loops, because before optimization
/// they disagree with drifted odometry just as strongly as false ones do.
class PoseGraph {
 public:
  /// @brief Add a node with its initial pose; returns its index.
  std::size_t addNode(const Sophus::SE3d& world_from_node);

  /// @brief Add a trusted edge measuring from_T_to. Returns false on invalid input.
  bool addOdometryEdge(std::size_t from, std::size_t to, const Sophus::SE3d& from_T_to,
                       const EdgeNoise& noise);

  /// @brief Add a loop edge that optimization may reject. Returns false on invalid input.
  bool addLoopEdge(std::size_t from, std::size_t to, const Sophus::SE3d& from_T_to,
                   const EdgeNoise& noise);

  /// @brief Optimize all poses in place. On failure the poses are left unchanged.
  OptimizationResult optimize(const OptimizerParams& params = {});

  /// @brief Current node poses, in insertion order.
  const std::vector<Sophus::SE3d>& poses() const;

 private:
  /// @brief A relative-pose constraint.
  struct Edge {
    std::size_t from;         ///< Reference node.
    std::size_t to;           ///< Measured node.
    Sophus::SE3d from_T_to;   ///< Measured relative pose.
    Sophus::Vector6d sqrt_information;  ///< Inverse sigmas, translation first.
    bool is_loop;             ///< Whether optimize() may down-weight it.
    double weight;            ///< Current robust weight, always 1 for odometry.
  };

  bool addEdge(std::size_t from, std::size_t to, const Sophus::SE3d& from_T_to,
               const EdgeNoise& noise, bool is_loop);
  static Sophus::Vector6d normalizedResidual(const Edge& edge,
                                             const std::vector<Sophus::SE3d>& poses);
  double totalCost(const std::vector<Sophus::SE3d>& poses) const;
  bool minimize(const OptimizerParams& params, int& iterations);
  double maxLoopResidual() const;
  void updateLoopWeights(double scale);

  std::vector<Sophus::SE3d> poses_;  ///< Node poses, world_from_node.
  std::vector<Edge> edges_;          ///< All constraints.
};

}  // namespace slam_stack::pose_graph
