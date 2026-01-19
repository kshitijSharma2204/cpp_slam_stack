#pragma once

#include <filesystem>
#include <optional>

#include "kitti/DataLoader.hpp"

namespace slam_stack::config {

std::optional<slam_stack::data_loader::DatasetPaths> readDatasetPaths(
    const std::filesystem::path& json_path,
    const std::filesystem::path& base_dir = std::filesystem::current_path());

}  // namespace slam_stack::config