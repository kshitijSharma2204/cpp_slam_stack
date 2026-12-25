#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "config/ConfigReader.hpp"

namespace {

std::filesystem::path writeConfig(const std::string& name, const std::string& extra) {
  const auto path = std::filesystem::temp_directory_path() / name;
  std::ofstream(path) << R"({"kitti": {"00": {"velodyne_points_root": "/v", "oxts_root": "/o")"
                      << extra << "}}}";
  return path;
}

}  // namespace

TEST(ConfigReader, VerticalAngleOffsetDefaultsToZero) {
  const auto config = writeConfig("slam_stack_config_default.json", "");

  const auto paths = slam_stack::config::readDatasetPaths(config, "00");

  ASSERT_TRUE(paths.has_value());
  EXPECT_DOUBLE_EQ(paths->vertical_angle_offset_deg, 0.0);
}

TEST(ConfigReader, ReadsVerticalAngleOffset) {
  const auto config =
      writeConfig("slam_stack_config_offset.json", R"(, "vertical_angle_offset_deg": 0.205)");

  const auto paths = slam_stack::config::readDatasetPaths(config, "00");

  ASSERT_TRUE(paths.has_value());
  EXPECT_DOUBLE_EQ(paths->vertical_angle_offset_deg, 0.205);
}

TEST(ConfigReader, RejectsNonNumericVerticalAngleOffset) {
  const auto config =
      writeConfig("slam_stack_config_bad.json", R"(, "vertical_angle_offset_deg": "big")");

  EXPECT_FALSE(slam_stack::config::readDatasetPaths(config, "00").has_value());
}
