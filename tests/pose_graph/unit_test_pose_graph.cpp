#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include "pose_graph/PoseGraph.hpp"
#include "pose_graph/TrajectoryCorrection.hpp"

using slam_stack::pose_graph::EdgeNoise;
using slam_stack::pose_graph::PoseGraph;

namespace {

constexpr int kPerLap = 100;
const EdgeNoise kOdometryNoise{0.05, 0.005};
const EdgeNoise kLoopNoise{0.1, 0.01};

// Two laps of a 50 m radius circle, so every pose in lap two revisits one from lap one.
std::vector<Sophus::SE3d> makeTwoLaps() {
  std::vector<Sophus::SE3d> poses;
  for (int i = 0; i < 2 * kPerLap; ++i) {
    const double angle = 2.0 * std::numbers::pi * i / kPerLap;
    poses.emplace_back(Sophus::SO3d::rotZ(angle),
                       Eigen::Vector3d(50.0 * std::sin(angle), 50.0 * (1.0 - std::cos(angle)), 0.0));
  }
  return poses;
}

// Odometry with a constant per-step bias: 1% scale, plus slight yaw and pitch.
PoseGraph makeDriftedGraph(const std::vector<Sophus::SE3d>& truth) {
  Sophus::Vector6d bias;
  bias << 0.03, 0.0, 0.0, 0.0, 0.0003, 0.001;
  PoseGraph graph;
  Sophus::SE3d pose = truth.front();
  graph.addNode(pose);
  for (std::size_t i = 1; i < truth.size(); ++i) {
    const Sophus::SE3d step = truth[i - 1].inverse() * truth[i] * Sophus::SE3d::exp(bias);
    pose = pose * step;
    graph.addNode(pose);
    graph.addOdometryEdge(i - 1, i, step, kOdometryNoise);
  }
  return graph;
}

void addTrueLoops(PoseGraph& graph, const std::vector<Sophus::SE3d>& truth) {
  for (std::size_t i = kPerLap; i < truth.size(); i += 10) {
    const std::size_t earlier = i - kPerLap;
    ASSERT_TRUE(graph.addLoopEdge(earlier, i, truth[earlier].inverse() * truth[i], kLoopNoise));
  }
}

// Largest error of lap two relative to lap one, which is what a loop closure should fix.
double maxRevisitError(const std::vector<Sophus::SE3d>& poses,
                       const std::vector<Sophus::SE3d>& truth) {
  double worst = 0.0;
  for (std::size_t i = kPerLap; i < poses.size(); ++i) {
    const std::size_t j = i - kPerLap;
    const Sophus::SE3d error =
        (truth[j].inverse() * truth[i]).inverse() * (poses[j].inverse() * poses[i]);
    worst = std::max(worst, error.translation().norm());
  }
  return worst;
}

}  // namespace

TEST(PoseGraph, WithoutLoopsPosesStayPut) {
  const auto truth = makeTwoLaps();
  PoseGraph graph = makeDriftedGraph(truth);
  const auto before = graph.poses();

  const auto result = graph.optimize();

  ASSERT_TRUE(result.success);
  for (std::size_t i = 0; i < before.size(); ++i) {
    EXPECT_LT((before[i].inverse() * graph.poses()[i]).log().norm(), 1e-9);
  }
}

TEST(PoseGraph, RecoversExactPosesFromPerturbedStart) {
  // Consistent measurements with a wrong starting guess must be solved to near zero cost;
  // this fails if the Jacobians are wrong.
  const auto truth = makeTwoLaps();
  PoseGraph graph;
  for (std::size_t i = 0; i < truth.size(); ++i) {
    Sophus::Vector6d offset = Sophus::Vector6d::Zero();
    if (i > 0) {
      const auto t = static_cast<double>(i);
      offset << std::sin(t), std::cos(t), 0.5 * std::sin(2 * t), 0.1 * std::cos(3 * t),
          0.1 * std::sin(t), 0.2 * std::cos(t);
    }
    graph.addNode(truth[i] * Sophus::SE3d::exp(offset));
  }
  for (std::size_t i = 1; i < truth.size(); ++i) {
    graph.addOdometryEdge(i - 1, i, truth[i - 1].inverse() * truth[i], kOdometryNoise);
  }

  const auto result = graph.optimize();

  ASSERT_TRUE(result.success);
  EXPECT_LT(result.iterations, 20);
  for (std::size_t i = 0; i < truth.size(); ++i) {
    EXPECT_LT((truth[i].inverse() * graph.poses()[i]).log().norm(), 1e-5);
  }
}

TEST(PoseGraph, TrueLoopsRemoveKnownDrift) {
  const auto truth = makeTwoLaps();
  PoseGraph graph = makeDriftedGraph(truth);
  addTrueLoops(graph, truth);
  const double before = maxRevisitError(graph.poses(), truth);

  const auto result = graph.optimize();

  ASSERT_TRUE(result.success);
  ASSERT_GT(before, 4.0);  // The drift is large enough to be worth correcting.
  EXPECT_LT(maxRevisitError(graph.poses(), truth), 0.3);
  for (const double weight : result.loop_weights) {
    EXPECT_GT(weight, 0.5);
  }
}

TEST(PoseGraph, FalseLoopIsRejectedWhileTrueLoopsAreKept) {
  const auto truth = makeTwoLaps();
  PoseGraph graph = makeDriftedGraph(truth);
  addTrueLoops(graph, truth);
  // Claims two places on opposite sides of the circle, 100 m apart, are the same.
  ASSERT_TRUE(graph.addLoopEdge(25, 175, Sophus::SE3d(), kLoopNoise));

  const auto result = graph.optimize();

  ASSERT_TRUE(result.success);
  ASSERT_EQ(result.loop_weights.size(), 11u);
  EXPECT_LT(result.loop_weights.back(), 0.01);
  for (std::size_t i = 0; i + 1 < result.loop_weights.size(); ++i) {
    EXPECT_GT(result.loop_weights[i], 0.5);
  }
  EXPECT_LT(maxRevisitError(graph.poses(), truth), 0.3);
}

TEST(PoseGraph, RejectsInvalidEdges) {
  PoseGraph graph;
  graph.addNode(Sophus::SE3d());
  graph.addNode(Sophus::SE3d());

  EXPECT_FALSE(graph.addOdometryEdge(0, 2, Sophus::SE3d(), kOdometryNoise));
  EXPECT_FALSE(graph.addOdometryEdge(1, 1, Sophus::SE3d(), kOdometryNoise));
  EXPECT_FALSE(graph.addLoopEdge(0, 1, Sophus::SE3d(), EdgeNoise{0.0, 0.01}));
  EXPECT_FALSE(graph.optimize().success);
}

TEST(PoseGraph, DisconnectedNodeFailsAndLeavesPosesUnchanged) {
  PoseGraph graph;
  graph.addNode(Sophus::SE3d());
  graph.addNode(Sophus::SE3d::transX(1.0));
  graph.addNode(Sophus::SE3d::transX(5.0));
  graph.addOdometryEdge(0, 1, Sophus::SE3d::transX(2.0), kOdometryNoise);

  EXPECT_FALSE(graph.optimize().success);
  EXPECT_DOUBLE_EQ(graph.poses()[1].translation().x(), 1.0);
}

TEST(TrajectoryCorrection, ScansFollowTheirKeyframe) {
  std::vector<Sophus::SE3d> trajectory;
  for (int i = 0; i < 6; ++i) {
    trajectory.push_back(Sophus::SE3d::transX(i));
  }
  std::vector<slam_stack::mapping::Keyframe> keyframes{{0, trajectory[0], {}},
                                                       {3, trajectory[3], {}}};
  const std::vector<Sophus::SE3d> optimized{trajectory[0],
                                            Sophus::SE3d::transY(2.0) * trajectory[3]};

  const auto corrected =
      slam_stack::pose_graph::correctTrajectory(trajectory, keyframes, optimized);

  ASSERT_TRUE(corrected.has_value());
  ASSERT_EQ(corrected->size(), 6u);
  EXPECT_NEAR((*corrected)[2].translation().y(), 0.0, 1e-12);
  EXPECT_NEAR((*corrected)[5].translation().y(), 2.0, 1e-12);
  EXPECT_NEAR((*corrected)[5].translation().x(), 5.0, 1e-12);
}

TEST(TrajectoryCorrection, RejectsMismatchedInput) {
  const std::vector<Sophus::SE3d> trajectory(2);
  const std::vector<slam_stack::mapping::Keyframe> keyframes{{5, Sophus::SE3d(), {}}};

  EXPECT_FALSE(slam_stack::pose_graph::correctTrajectory(trajectory, keyframes, {Sophus::SE3d()}));
  EXPECT_FALSE(slam_stack::pose_graph::correctTrajectory(trajectory, {}, {}));
}
