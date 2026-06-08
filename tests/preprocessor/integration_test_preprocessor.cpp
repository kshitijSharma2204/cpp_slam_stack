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

inline ScanPoints getPoints(std::string_view req) {
  using P = data_types::PointXYZ_I;
  constexpr int kN = 50;
  constexpr int kInvalids = 10;
  constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
  constexpr float kInf = std::numeric_limits<float>::infinity();

  std::mt19937 rng{42};

  if (req == "valid" || req == "nan" || req == "mixed") {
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
    } else {  // "mixed"
      std::uniform_int_distribution<int> type(0, 1);
      for (int i : idx) corrupt(pts[i], type(rng) == 0 ? kNaN : (sign(rng) ? kInf : -kInf));
    }
    return {std::move(pts), kInvalids};
  }

  if (req == "single") return {{{5.0f, 0.0f, 0.0f, 1.0f}}, 0};

  return {{}, 0};
}

inline preprocessor::PreprocessorParams makeParams(bool invalid, bool range, bool downsample,
                                                   float min_r = 0.0f, float max_r = 0.0f,
                                                   float vox = 0.0f) {
  return {min_r, max_r, vox, invalid, range, downsample};
}

}  // namespace

TEST(Pipeline, EmptyScanReturnsEmptyScanWithZeroStats) {
  data_types::LidarScan scan;

  preprocessor::Preprocessor pp{
      makeParams(true, true, true, kTestMinRange, kTestMaxRange, kTestVoxelSize)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_TRUE(result.points.empty());
  EXPECT_EQ(pp.stats().points_in, 0u);
  EXPECT_EQ(pp.stats().invalids_rejected, 0u);
  EXPECT_EQ(pp.stats().out_of_range_rejected, 0u);
  EXPECT_EQ(pp.stats().downsampled_to, 0u);
}

TEST(Pipeline, SingleValidPointPassesThroughFullPipeline) {
  auto sp = getPoints("single");
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  // {5, 0, 0}: finite, dist=5 in [2,20], one voxel survives all three filters
  preprocessor::Preprocessor pp{
      makeParams(true, true, true, kTestMinRange, kTestMaxRange, kTestVoxelSize)};
  auto result = pp.preprocess(std::move(scan));

  EXPECT_EQ(result.points.size(), 1u);
}

TEST(Pipeline, StatsResetBetweenConsecutiveCalls) {
  auto sp_nan = getPoints("nan");
  auto sp_valid = getPoints("valid");
  const std::size_t valid_total = sp_valid.points.size();

  data_types::LidarScan scan_nan, scan_valid;
  scan_nan.points = std::move(sp_nan.points);
  scan_valid.points = std::move(sp_valid.points);

  preprocessor::Preprocessor pp{makeParams(true, false, false)};
  pp.preprocess(std::move(scan_nan));    // invalids_rejected = 10
  pp.preprocess(std::move(scan_valid));  // stats reset: invalids_rejected should be 0

  EXPECT_EQ(pp.stats().points_in, valid_total);
  EXPECT_EQ(pp.stats().invalids_rejected, 0u);
}

TEST(Pipeline, PointsInReflectsRawInputBeforeAnyFiltering) {
  auto sp = getPoints("nan");
  const std::size_t raw_total = sp.points.size();
  data_types::LidarScan scan;
  scan.points = std::move(sp.points);

  preprocessor::Preprocessor pp{makeParams(true, false, false)};
  pp.preprocess(std::move(scan));

  EXPECT_EQ(pp.stats().points_in, raw_total);
}
