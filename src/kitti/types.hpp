/**
 * @file types.hpp
 * @author Kshitij Sharma (you@domain.com)
 * @brief 
 * @version 0.1
 * @date 2025-12-15
 * 
 * @copyright Copyright (c) 2025
 * 
 */

#pragma once

#include <chrono>
#include <vector>
#include <filesystem>
#include <cstdint>

namespace slam_stack
{
namespace types
{
  struct Point3D_I {
  float x{0};
  float y{0};
  float z{0};
  float intensity{0};
};
struct Timestamp {
  std::chrono::nanoseconds val{0};
};

struct LidarScan {
  Timestamp t{};
  std::vector<Point3D_I> points;
  uint32_t index{0};
};
struct Sequence {
  std::filesystem::path root;
  std::vector<Timestamp> times;
  std::vector<std::filesystem::path> bin_paths;
};

} // namespace types
} // namespace slam_stack
