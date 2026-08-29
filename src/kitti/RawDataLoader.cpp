#include "RawDataLoader.hpp"

#include <algorithm>
#include <fstream>

#include "kitti/OxtsLoader.hpp"
#include "kitti/RawTimestampParser.hpp"

namespace slam_stack::data_loader {

RawDataLoader::RawDataLoader(RawDatasetPaths paths) : paths_{std::move(paths)} {}

bool RawDataLoader::loadSequenceMetadata() {
  const std::filesystem::path bin_dir = paths_.velodyne_points_root / "data";
  const std::filesystem::path timestamps_file = paths_.velodyne_points_root / "timestamps.txt";
  const std::filesystem::path timestamps_start_file =
      paths_.velodyne_points_root / "timestamps_start.txt";
  const std::filesystem::path timestamps_end_file =
      paths_.velodyne_points_root / "timestamps_end.txt";

  if (!std::filesystem::exists(bin_dir) || !std::filesystem::exists(timestamps_file) ||
      !std::filesystem::exists(timestamps_start_file) ||
      !std::filesystem::exists(timestamps_end_file)) {
    return false;
  }

  bin_paths_.clear();
  for (const auto& entry : std::filesystem::directory_iterator(bin_dir)) {
    if (entry.is_regular_file() && entry.path().extension() == ".bin") {
      bin_paths_.push_back(entry.path());
    }
  }
  std::sort(bin_paths_.begin(), bin_paths_.end());

  std::vector<slam_stack::data_types::RawTimestamp> trigger_times;
  std::vector<slam_stack::data_types::RawTimestamp> start_times;
  std::vector<slam_stack::data_types::RawTimestamp> end_times;

  if (!slam_stack::kitti_raw::parseTimestampFile(timestamps_file, trigger_times) ||
      !slam_stack::kitti_raw::parseTimestampFile(timestamps_start_file, start_times) ||
      !slam_stack::kitti_raw::parseTimestampFile(timestamps_end_file, end_times)) {
    return false;
  }

  const std::size_t n = bin_paths_.size();
  if (trigger_times.size() != n || start_times.size() != n || end_times.size() != n) {
    return false;
  }

  auto oxts = slam_stack::kitti_raw::loadOxtsFrames(paths_.oxts_root);
  if (!oxts.has_value() || oxts->size() != n) {
    return false;
  }
  oxts_frames_ = std::move(*oxts);

  windows_.clear();
  windows_.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    slam_stack::data_types::RawScanWindow window;
    window.start = start_times[i];
    window.trigger = trigger_times[i];
    window.end = end_times[i];
    windows_.push_back(window);
  }

  metadata_loaded_ = true;
  return true;
}

std::size_t RawDataLoader::scanCount() const noexcept { return bin_paths_.size(); }

const std::vector<slam_stack::data_types::RawScanWindow>& RawDataLoader::windows() const noexcept {
  return windows_;
}

std::optional<slam_stack::data_types::RawLidarScan> RawDataLoader::loadScan(
    uint32_t index) const {
  if (!metadata_loaded_ || index >= bin_paths_.size()) {
    return std::nullopt;
  }

  std::ifstream in(bin_paths_[index], std::ios::binary);
  if (!in.is_open()) {
    return std::nullopt;
  }

  in.seekg(0, std::ios::end);
  const std::streamsize size = in.tellg();
  in.seekg(0, std::ios::beg);

  if (size <= 0 || (size % 16) != 0) {
    return std::nullopt;
  }

  const std::size_t num_points = static_cast<std::size_t>(size / 16);
  std::vector<float> buf(num_points * 4);
  in.read(reinterpret_cast<char*>(buf.data()),
          static_cast<std::streamsize>(buf.size() * sizeof(float)));
  if (!in) {
    return std::nullopt;
  }

  slam_stack::data_types::RawLidarScan scan;
  scan.index = index;
  scan.window = windows_[index];
  scan.oxts = oxts_frames_[index];
  scan.points.reserve(num_points);
  for (std::size_t i = 0; i < num_points; ++i) {
    slam_stack::data_types::PointXYZ_I p;
    p.x = buf[i * 4 + 0];
    p.y = buf[i * 4 + 1];
    p.z = buf[i * 4 + 2];
    p.intensity = buf[i * 4 + 3];
    scan.points.push_back(p);
  }
  return scan;
}

}  // namespace slam_stack::data_loader
