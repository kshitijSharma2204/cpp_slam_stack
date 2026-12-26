#include "pose_graph/PoseGraph.hpp"

#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>
#include <algorithm>
#include <cmath>

namespace slam_stack::pose_graph {

namespace {

constexpr double kInitialDamping = 1e-6;
constexpr double kMinDamping = 1e-12;
constexpr double kMaxDamping = 1e8;
constexpr double kDampingFactor = 10.0;
constexpr double kGncStep = 1.4;  // Annealing rate recommended by Yang et al. (GNC, 2020).

using SparseMatrix = Eigen::SparseMatrix<double>;
using Triplets = std::vector<Eigen::Triplet<double>>;

/// @brief First column of a node's block; node 0 is fixed and has no block.
Eigen::Index blockStart(std::size_t node) { return 6 * (static_cast<Eigen::Index>(node) - 1); }

void addBlock(Triplets& triplets, std::size_t row_node, std::size_t col_node,
              const Sophus::Matrix6d& block) {
  if (row_node == 0 || col_node == 0) {
    return;
  }
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      triplets.emplace_back(blockStart(row_node) + r, blockStart(col_node) + c, block(r, c));
    }
  }
}

}  // namespace

std::size_t PoseGraph::addNode(const Sophus::SE3d& world_from_node) {
  poses_.push_back(world_from_node);
  return poses_.size() - 1;
}

bool PoseGraph::addOdometryEdge(std::size_t from, std::size_t to, const Sophus::SE3d& from_T_to,
                                const EdgeNoise& noise) {
  return addEdge(from, to, from_T_to, noise, /*is_loop=*/false);
}

bool PoseGraph::addLoopEdge(std::size_t from, std::size_t to, const Sophus::SE3d& from_T_to,
                            const EdgeNoise& noise) {
  return addEdge(from, to, from_T_to, noise, /*is_loop=*/true);
}

bool PoseGraph::addEdge(std::size_t from, std::size_t to, const Sophus::SE3d& from_T_to,
                        const EdgeNoise& noise, bool is_loop) {
  if (from >= poses_.size() || to >= poses_.size() || from == to ||
      !(noise.translation_m > 0.0) || !(noise.rotation_rad > 0.0) ||
      !from_T_to.matrix().allFinite()) {
    return false;
  }
  Sophus::Vector6d sqrt_information;
  sqrt_information << Eigen::Vector3d::Constant(1.0 / noise.translation_m),
      Eigen::Vector3d::Constant(1.0 / noise.rotation_rad);
  edges_.push_back(Edge{from, to, from_T_to, sqrt_information, is_loop, 1.0});
  return true;
}

Sophus::Vector6d PoseGraph::normalizedResidual(const Edge& edge,
                                               const std::vector<Sophus::SE3d>& poses) {
  const Sophus::SE3d error =
      edge.from_T_to.inverse() * poses[edge.from].inverse() * poses[edge.to];
  return edge.sqrt_information.cwiseProduct(error.log());
}

double PoseGraph::totalCost(const std::vector<Sophus::SE3d>& poses) const {
  double cost = 0.0;
  for (const auto& edge : edges_) {
    cost += edge.weight * normalizedResidual(edge, poses).squaredNorm();
  }
  return cost;
}

bool PoseGraph::minimize(const OptimizerParams& params, int& iterations) {
  const Eigen::Index dim = 6 * (static_cast<Eigen::Index>(poses_.size()) - 1);
  Eigen::SimplicialLDLT<SparseMatrix> solver;
  bool pattern_analyzed = false;
  double damping = kInitialDamping;
  double cost = totalCost(poses_);

  for (int i = 0; i < params.max_iterations; ++i) {
    Triplets triplets;
    triplets.reserve(edges_.size() * 144);
    Eigen::VectorXd gradient = Eigen::VectorXd::Zero(dim);

    for (const auto& edge : edges_) {
      const Sophus::SE3d to_T_from = poses_[edge.to].inverse() * poses_[edge.from];
      const Sophus::Vector6d error =
          (edge.from_T_to.inverse() * to_T_from.inverse()).log();

      // Poses are perturbed on the right, T * exp(d), so the residual's derivative uses
      // the inverse right Jacobian, which equals the inverse left Jacobian at -error.
      const Sophus::Matrix6d jacobian_to =
          edge.sqrt_information.asDiagonal() * Sophus::SE3d::leftJacobianInverse(-error);
      const Sophus::Matrix6d jacobian_from = -jacobian_to * to_T_from.Adj();
      const Sophus::Vector6d residual = edge.sqrt_information.cwiseProduct(error);

      const double w = edge.weight;
      const Sophus::Matrix6d cross = w * jacobian_from.transpose() * jacobian_to;
      addBlock(triplets, edge.from, edge.from, w * jacobian_from.transpose() * jacobian_from);
      addBlock(triplets, edge.to, edge.to, w * jacobian_to.transpose() * jacobian_to);
      addBlock(triplets, edge.from, edge.to, cross);
      addBlock(triplets, edge.to, edge.from, cross.transpose());
      if (edge.from != 0) {
        gradient.segment<6>(blockStart(edge.from)) += w * jacobian_from.transpose() * residual;
      }
      if (edge.to != 0) {
        gradient.segment<6>(blockStart(edge.to)) += w * jacobian_to.transpose() * residual;
      }
    }

    SparseMatrix hessian(dim, dim);
    hessian.setFromTriplets(triplets.begin(), triplets.end());
    const Eigen::VectorXd diagonal = hessian.diagonal();
    if (diagonal.minCoeff() <= 0.0) {
      return false;  // A node has no edges, so its pose is undetermined.
    }

    // Raise damping until a step reduces the cost.
    bool accepted = false;
    double previous_cost = cost;
    while (!accepted && damping <= kMaxDamping) {
      SparseMatrix damped = hessian;
      damped.diagonal() += damping * diagonal;
      if (!pattern_analyzed) {
        solver.analyzePattern(damped);
        pattern_analyzed = true;
      }
      solver.factorize(damped);
      if (solver.info() == Eigen::Success) {
        const Eigen::VectorXd step = solver.solve(-gradient);
        if (step.allFinite()) {
          std::vector<Sophus::SE3d> candidate = poses_;
          for (std::size_t node = 1; node < candidate.size(); ++node) {
            candidate[node] *= Sophus::SE3d::exp(step.segment<6>(blockStart(node)));
          }
          const double candidate_cost = totalCost(candidate);
          if (candidate_cost <= cost) {
            poses_ = std::move(candidate);
            cost = candidate_cost;
            damping = std::max(damping / kDampingFactor, kMinDamping);
            accepted = true;
            continue;
          }
        }
      }
      damping *= kDampingFactor;
    }

    if (!accepted) {
      // No downhill step exists at numerical precision, so this is a minimum.
      return std::isfinite(cost);
    }
    ++iterations;
    if (previous_cost - cost <= params.relative_cost_tolerance * previous_cost) {
      break;
    }
  }
  return std::isfinite(cost);
}

double PoseGraph::maxLoopResidual() const {
  double largest = 0.0;
  for (const auto& edge : edges_) {
    if (edge.is_loop) {
      largest = std::max(largest, normalizedResidual(edge, poses_).squaredNorm());
    }
  }
  return largest;
}

void PoseGraph::updateLoopWeights(double scale) {
  for (auto& edge : edges_) {
    if (edge.is_loop) {
      const double chi2 = normalizedResidual(edge, poses_).squaredNorm();
      edge.weight = std::pow(scale / (chi2 + scale), 2);
    }
  }
}

OptimizationResult PoseGraph::optimize(const OptimizerParams& params) {
  OptimizationResult result;
  if (poses_.size() < 2 || edges_.empty() || params.max_iterations <= 0 ||
      !(params.loop_outlier_chi2 > 0.0)) {
    return result;
  }

  const std::vector<Sophus::SE3d> original = poses_;
  for (auto& edge : edges_) {
    edge.weight = 1.0;
  }
  result.initial_cost = totalCost(poses_);

  bool ok = minimize(params, result.iterations);

  // Tighten the loss from nearly quadratic (every loop trusted) to its final width.
  double control = std::max(1.0, 2.0 * maxLoopResidual() / params.loop_outlier_chi2);
  const bool has_loops = std::any_of(edges_.begin(), edges_.end(),
                                     [](const Edge& edge) { return edge.is_loop; });
  while (ok && has_loops) {
    updateLoopWeights(control * params.loop_outlier_chi2);
    ok = minimize(params, result.iterations);
    if (control <= 1.0) {
      break;
    }
    control = std::max(1.0, control / kGncStep);
  }

  if (!ok) {
    poses_ = original;
    return result;
  }

  result.success = true;
  result.final_cost = totalCost(poses_);
  for (const auto& edge : edges_) {
    if (edge.is_loop) {
      result.loop_weights.push_back(edge.weight);
    }
  }
  return result;
}

const std::vector<Sophus::SE3d>& PoseGraph::poses() const { return poses_; }

}  // namespace slam_stack::pose_graph
