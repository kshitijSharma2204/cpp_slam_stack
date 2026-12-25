#include "ConfigReader.hpp"

#include <fstream>
#include <nlohmann/json.hpp>
#include <string>

namespace slam_stack::config {

/// @brief Resolves a relative path against base_dir; absolute paths pass through unchanged.
static std::filesystem::path resolvePath(const std::filesystem::path& p,
                                         const std::filesystem::path& base_dir) {
  if (p.is_absolute()) {
    return p;
  }
  return base_dir / p;
}

std::optional<slam_stack::data_loader::DatasetPaths> readDatasetPaths(
    const std::filesystem::path& json_path, const std::string& seq_id,
    const std::filesystem::path& base_dir) {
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
    const auto& kitti = j.at("kitti");
    if (!kitti.contains(seq_id)) {
      return std::nullopt;
    }
    const auto& seq = kitti.at(seq_id);

    if (!seq.contains("velodyne_points_root") || !seq.contains("oxts_root")) {
      return std::nullopt;
    }

    slam_stack::data_loader::DatasetPaths paths;
    paths.velodyne_points_root =
        resolvePath(seq.at("velodyne_points_root").get<std::string>(), base_dir);
    paths.oxts_root = resolvePath(seq.at("oxts_root").get<std::string>(), base_dir);

    paths.vertical_angle_offset_deg = seq.value("vertical_angle_offset_deg", 0.0);

    return paths;
  } catch (...) {
    return std::nullopt;
  }
}

}  // namespace slam_stack::config
