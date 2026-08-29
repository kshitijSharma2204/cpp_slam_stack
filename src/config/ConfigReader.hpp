/**
 * @file ConfigReader.hpp
 * @author Kshitij Sharma
 * @brief Contains the method for reading the dataset paths from the config file
 * @version 0.1
 * @date 2026-01-23
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <filesystem>
#include <optional>
#include <string>

#include "kitti/DataLoader.hpp"
#include "kitti/RawDataLoader.hpp"

namespace slam_stack::config {

std::optional<slam_stack::data_loader::DatasetPaths> readDatasetPaths(
    const std::filesystem::path& json_path,
    const std::filesystem::path& base_dir = std::filesystem::current_path());

/// @brief Read raw-KITTI dataset paths for one sequence from `kitti_raw.<seq_id>` in the
/// config JSON.
std::optional<slam_stack::data_loader::RawDatasetPaths> readRawDatasetPaths(
    const std::filesystem::path& json_path, const std::string& seq_id,
    const std::filesystem::path& base_dir = std::filesystem::current_path());

}  // namespace slam_stack::config