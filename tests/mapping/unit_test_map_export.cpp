#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "mapping/MapExport.hpp"

using slam_stack::mapping::Keyframe;

TEST(MapExport, WritesPointsAtTheGivenPoses) {
  const auto path = std::filesystem::temp_directory_path() / "slam_stack_map_export.ply";
  const std::vector<Keyframe> keyframes{{0, Sophus::SE3d(), {{1.0f, 2.0f, 3.0f, 0.5f}}}};

  ASSERT_TRUE(slam_stack::mapping::writeMapPly(keyframes, {Sophus::SE3d::transX(10.0)}, path));

  std::ifstream in(path, std::ios::binary);
  std::string line;
  bool has_count = false;
  while (std::getline(in, line) && line != "end_header") {
    has_count = has_count || line == "element vertex 1";
  }
  EXPECT_TRUE(has_count);
  std::array<float, 4> values{};
  in.read(reinterpret_cast<char*>(values.data()), sizeof(values));
  ASSERT_TRUE(in.good());
  EXPECT_FLOAT_EQ(values[0], 11.0f);
  EXPECT_FLOAT_EQ(values[2], 3.0f);
  EXPECT_FLOAT_EQ(values[3], 0.5f);
}

TEST(MapExport, ReportsFailure) {
  EXPECT_FALSE(slam_stack::mapping::writeMapPly({}, {Sophus::SE3d()}, "unused.ply"));
  EXPECT_FALSE(slam_stack::mapping::writeMapPly({}, {}, "/does/not/exist/map.ply"));
}
