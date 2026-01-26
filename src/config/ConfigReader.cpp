#include "ConfigReader.hpp"

#include <fstream>
#include <nlohmann/json.hpp>
#include <string>

namespace slam_stack::config {

static std::filesystem::path resolvePath(const std::filesystem::path& p,
                                         const std::filesystem::path& base_dir) {
  if (p.is_absolute()) {
    return p;
  }
  return base_dir / p;
}

std::optional<slam_stack::data_loader::DatasetPaths> readDatasetPaths(
    const std::filesystem::path& json_path, const std::filesystem::path& base_dir) {
  std::ifstream in(json_path);
  if (!in.is_open()) {
    return std::nullopt;
  }

  nlohmann::json j;
  try {
    in >> j;
  } catch (...) {
    return std::nullopt;
  }

  try {
    if (!j.contains("kitti")) {
      return std::nullopt;
    }
    const auto& k = j.at("kitti");

    if (!k.contains("calib_root") || !k.contains("velodyne_root") || !k.contains("poses_root")) {
      return std::nullopt;
    }

    slam_stack::data_loader::DatasetPaths paths;
    paths.calib_root = resolvePath(k.at("calib_root").get<std::string>(), base_dir);
    paths.velodyne_root = resolvePath(k.at("velodyne_root").get<std::string>(), base_dir);
    paths.poses_root = resolvePath(k.at("poses_root").get<std::string>(), base_dir);

    return paths;
  } catch (...) {
    return std::nullopt;
  }
}

}  // namespace slam_stack::config
