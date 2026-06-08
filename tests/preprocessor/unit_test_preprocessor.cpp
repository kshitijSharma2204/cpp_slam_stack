#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <limits>
#include <numeric>
#include <random>
#include <vector>

#include "preprocessor/Preprocessor.hpp"
#include "preprocessor/PreprocessorTypes.hpp"

using namespace slam_stack;

namespace {

constexpr float kTestMinRange = 2.0f;
constexpr float kTestMaxRange = 20.0f;
constexpr float kTestVoxelSize = 1.0f;

struct ScanPoints {
  std::vector<data_types::PointXYZ_I> points;
  std::size_t expected_removed{0};
};

struct LidarScans {
  std::vector<data_types::LidarScan> scans;
  std::size_t expected_removed_per_scan{0};
};

// Generates points based on req:
//   "valid"           - 50 random finite points in [1, 50].
//   "nan"             - valid base + 10 NaN-injected at random axes/positions.
//   "inf"             - valid base + 10 ±inf at random axes/positions.
//   "zero_range"      - valid base + 10 {0,0,0,0} at random positions.
//   "mixed"           - valid base + 10 NaN or ±inf at random axes/positions.
//   "range_in"        - 40 x-axis points with dist in (2.5, 19.5).
//   "range_out"       - range_in base + 10 replaced with x=0.5 or x=25 (out of [2,20]).
//   "range_boundary"  - 2 points at exactly kTestMinRange and kTestMaxRange on x-axis.
//   "voxel_separate"  - 20 points each in a distinct voxel with kTestVoxelSize=1.
//   "voxel_same"      - 20 points all inside voxel (0,0,0) with kTestVoxelSize=1.
//   "voxel_centroid"  - 2 known points: centroid is exactly {0.5, 0.5, 0.5, 0.5}.
//   "empty"           - no points.
//   "single"          - one valid in-range point.

inline ScanPoints getPoints(std::string_view req) {
  using P = data_types::PointXYZ_I;
  constexpr int kN = 50;
  constexpr int kInvalids = 10;
  constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
  constexpr float kInf = std::numeric_limits<float>::infinity();

  std::mt19937 rng{42};

  // --- invalid filter ---
  if (req == "valid" || req == "nan" || req == "inf" || req == "zero_range" || req == "mixed") {
    std::uniform_real_distribution<float> coord(1.0f, 50.0f);
    std::vector<P> pts(kN);
    for (auto& p : pts) p = {coord(rng), coord(rng), coord(rng), coord(rng)};

    if (req == "valid") return {std::move(pts), 0};

    std::vector<int> idx(kN);
    std::iota(idx.begin(), idx.end(), 0);
    std::shuffle(idx.begin(), idx.end(), rng);
    idx.resize(kInvalids);

    std::uniform_int_distribution<int> axis(0, 2);
    std::bernoulli_distribution sign(0.5);

    auto corrupt = [&](P& p, float val) {
      switch (axis(rng)) {
        case 0:
          p.x = val;
          break;
        case 1:
          p.y = val;
          break;
        case 2:
          p.z = val;
          break;
      }
    };

    if (req == "nan") {
      for (int i : idx) corrupt(pts[i], kNaN);
    } else if (req == "inf") {
      for (int i : idx) corrupt(pts[i], sign(rng) ? kInf : -kInf);
    } else if (req == "zero_range") {
      for (int i : idx) pts[i] = {0.0f, 0.0f, 0.0f, 0.0f};
    } else {  // "mixed"
      std::uniform_int_distribution<int> type(0, 1);
      for (int i : idx) corrupt(pts[i], type(rng) == 0 ? kNaN : (sign(rng) ? kInf : -kInf));
    }
    return {std::move(pts), kInvalids};
  }

  // --- range filter ---
  if (req == "range_in" || req == "range_out") {
    std::uniform_real_distribution<float> r(2.5f, 19.5f);
    std::vector<P> pts(40);
    for (auto& p : pts) p = {r(rng), 0.0f, 0.0f, 0.5f};

    if (req == "range_in") return {std::move(pts), 0};

    std::vector<int> idx(40);
    std::iota(idx.begin(), idx.end(), 0);
    std::shuffle(idx.begin(), idx.end(), rng);
    idx.resize(kInvalids);
    std::bernoulli_distribution close_or_far(0.5);
    for (int i : idx) pts[i].x = close_or_far(rng) ? 0.5f : 25.0f;
    return {std::move(pts), kInvalids};
  }
  if (req == "range_boundary") {
    return {{{kTestMinRange, 0.0f, 0.0f, 0.5f}, {kTestMaxRange, 0.0f, 0.0f, 0.5f}}, 0};
  }

  // --- voxel downsample ---
  if (req == "voxel_separate") {
    constexpr int N = 20;
    std::vector<P> pts(N);
    for (int i = 0; i < N; ++i) pts[i] = {i + 0.5f, 0.5f, 0.5f, 0.5f};
    return {std::move(pts), 0};
  }
  if (req == "voxel_same") {
    std::uniform_real_distribution<float> d(0.1f, 0.9f);
    std::vector<P> pts(20);
    for (auto& p : pts) p = {d(rng), d(rng), d(rng), d(rng)};
    return {std::move(pts), 0};
  }
  if (req == "voxel_centroid") {
    // Both points in voxel (0,0,0); values chosen to give exact float centroid {0.5, 0.5, 0.5,
    // 0.5}.
    return {{{0.25f, 0.25f, 0.25f, 0.0f}, {0.75f, 0.75f, 0.75f, 1.0f}}, 0};
  }

  // --- pipeline ---
  if (req == "empty") return {{}, 0};
  if (req == "single") return {{{5.0f, 0.0f, 0.0f, 1.0f}}, 0};

  return {{}, 0};
}

inline LidarScans getLidarScans(std::string_view req) {
  constexpr int n = 20;
  std::vector<data_types::LidarScan> result;
  result.reserve(n);
  std::size_t expected = 0;
  for (int i = 0; i < n; ++i) {
    auto sp = getPoints(req);
    if (i == 0) expected = sp.expected_removed;
    data_types::LidarScan scan;
    scan.t.val = std::chrono::nanoseconds{i};
    scan.points = std::move(sp.points);
    scan.index = static_cast<uint32_t>(i + 1);
    result.push_back(std::move(scan));
  }
  return {std::move(result), expected};
}

inline preprocessor::PreprocessorParams makeParams(bool invalid, bool range, bool downsample,
                                                   float min_r = 0.0f, float max_r = 0.0f,
                                                   float vox = 0.0f) {
  return {min_r, max_r, vox, invalid, range, downsample};
}

}  // namespace

// #####################################################
// RejectInvalid
// #####################################################

TEST(RejectInvalid, AllValidScanPassThroughUnchanged) {
  auto sp = getPoints("valid");
  const std::size_t expected = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(true, false, false)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), expected);
}

TEST(RejectInvalid, NaNInXYZGetsRejected) {
  auto sp = getPoints("nan");
  const std::size_t total = sp.points.size();
  const std::size_t removed = sp.expected_removed;
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(true, false, false)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total - removed);
}

TEST(RejectInvalid, InfPositiveOrNegativeGetsRejected) {
  auto sp = getPoints("inf");
  const std::size_t total = sp.points.size();
  const std::size_t removed = sp.expected_removed;
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(true, false, false)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total - removed);
}

TEST(RejectInvalid, ZeroRangePointGetsRejected) {
  auto sp = getPoints("zero_range");
  const std::size_t total = sp.points.size();
  const std::size_t removed = sp.expected_removed;
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(true, false, false)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total - removed);
}

TEST(RejectInvalid, StatsCalculationIsCorrectAfterInvalidRejection) {
  auto sp = getPoints("mixed");
  const std::size_t total = sp.points.size();
  const std::size_t removed = sp.expected_removed;
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(true, false, false)};
  pp.preprocess(std::move(scan));

  EXPECT_EQ(pp.stats().points_in, total);
  EXPECT_EQ(pp.stats().invalids_rejected, removed);
}

TEST(RejectInvalid, InvalidsSurviveWhenRejectInvalidFilterIsDisabled) {
  auto sp = getPoints("nan");
  const std::size_t total = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, false, false)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total);
}

// #####################################################
// FilterRange
// #####################################################

TEST(FilterRange, PointsInsideRangeSurvive) {
  auto sp = getPoints("range_in");
  const std::size_t total = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, true, false, kTestMinRange, kTestMaxRange)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total);
}

TEST(FilterRange, PointsOutsideRangeAreRemoved) {
  auto sp = getPoints("range_out");
  const std::size_t total = sp.points.size();
  const std::size_t removed = sp.expected_removed;
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, true, false, kTestMinRange, kTestMaxRange)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total - removed);
}

TEST(FilterRange, PointsAtBoundaryAreKept) {
  auto sp = getPoints("range_boundary");
  const std::size_t total = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, true, false, kTestMinRange, kTestMaxRange)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total);
}

TEST(FilterRange, DegenerateConfigMaxLessThanMinIsNoOp) {
  auto sp = getPoints("range_in");
  const std::size_t total = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  // max < min → filterRange returns immediately without removing anything
  preprocessor::Preprocessor pp{makeParams(false, true, false, kTestMaxRange, kTestMinRange)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total);
}

TEST(FilterRange, StatsOutOfRangeRejectedIsCorrect) {
  auto sp = getPoints("range_out");
  const std::size_t total = sp.points.size();
  const std::size_t removed = sp.expected_removed;
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, true, false, kTestMinRange, kTestMaxRange)};
  pp.preprocess(std::move(scan));

  EXPECT_EQ(pp.stats().points_in, total);
  EXPECT_EQ(pp.stats().out_of_range_rejected, removed);
}

TEST(FilterRange, OutOfRangePointsSurviveWhenFilterIsDisabled) {
  auto sp = getPoints("range_out");
  const std::size_t total = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, false, false, kTestMinRange, kTestMaxRange)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total);
}

// #####################################################
// VoxelDownsample
// #####################################################

TEST(VoxelDownsample, AllPointsInSeparateVoxelsNoReduction) {
  auto sp = getPoints("voxel_separate");
  const std::size_t total = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, false, true, 0.0f, 0.0f, kTestVoxelSize)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total);
}

TEST(VoxelDownsample, AllPointsInSameVoxelCollapsesToOne) {
  auto sp = getPoints("voxel_same");
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, false, true, 0.0f, 0.0f, kTestVoxelSize)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), 1u);
}

TEST(VoxelDownsample, CentroidIsAverageOfVoxelPoints) {
  auto sp = getPoints("voxel_centroid");
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, false, true, 0.0f, 0.0f, kTestVoxelSize)};
  auto result = pp.preprocess(std::move(scan));

  ASSERT_EQ(result.points.size(), 1u);
  EXPECT_NEAR(result.points[0].x, 0.5f, 1e-5f);
  EXPECT_NEAR(result.points[0].y, 0.5f, 1e-5f);
  EXPECT_NEAR(result.points[0].z, 0.5f, 1e-5f);
  EXPECT_NEAR(result.points[0].intensity, 0.5f, 1e-5f);
}

TEST(VoxelDownsample, VoxelSizeZeroIsNoOp) {
  auto sp = getPoints("voxel_same");
  const std::size_t total = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  // voxel_size=0 → voxelDownsample returns immediately
  preprocessor::Preprocessor pp{makeParams(false, false, true, 0.0f, 0.0f, 0.0f)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total);
}

TEST(VoxelDownsample, StatsDownsampledToEqualsOccupiedVoxels) {
  auto sp = getPoints("voxel_separate");
  const std::size_t total = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, false, true, 0.0f, 0.0f, kTestVoxelSize)};
  pp.preprocess(std::move(scan));

  EXPECT_EQ(pp.stats().downsampled_to, total);
}

TEST(VoxelDownsample, PointsSurviveWhenDownsamplingIsDisabled) {
  auto sp = getPoints("voxel_same");
  const std::size_t total = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(false, false, false, 0.0f, 0.0f, kTestVoxelSize)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), total);
}
