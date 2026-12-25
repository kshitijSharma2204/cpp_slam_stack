#include "DataLoader.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numbers>

#include "kitti/OxtsLoader.hpp"
#include "kitti/TimestampParser.hpp"

namespace slam_stack::data_loader {

slam_stack::data_types::PointXYZ_I correctVerticalAngle(
    const slam_stack::data_types::PointXYZ_I& point, double offset_rad) {
  const double x = point.x;
  const double y = point.y;
  const double z = point.z;
  const double horizontal = std::hypot(x, y);
  if (horizontal < 1e-6) {
    return point;
  }

  // Raising the elevation is a 2D rotation in the (horizontal, z) plane.
  const double c = std::cos(offset_rad);
  const double s = std::sin(offset_rad);
  const double scale = (c * horizontal - s * z) / horizontal;

  slam_stack::data_types::PointXYZ_I corrected = point;
  corrected.x = static_cast<float>(x * scale);
  corrected.y = static_cast<float>(y * scale);
  corrected.z = static_cast<float>(s * horizontal + c * z);
  return corrected;
}

DataLoader::DataLoader(DatasetPaths paths) : paths_{std::move(paths)} {}

bool DataLoader::loadSequenceMetadata() {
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

  std::vector<slam_stack::data_types::Timestamp> trigger_times;
  std::vector<slam_stack::data_types::Timestamp> start_times;
  std::vector<slam_stack::data_types::Timestamp> end_times;

  if (!slam_stack::kitti::parseTimestampFile(timestamps_file, trigger_times) ||
      !slam_stack::kitti::parseTimestampFile(timestamps_start_file, start_times) ||
      !slam_stack::kitti::parseTimestampFile(timestamps_end_file, end_times)) {
    return false;
  }

  const std::size_t n = bin_paths_.size();
  if (trigger_times.size() != n || start_times.size() != n || end_times.size() != n) {
    return false;
  }

  auto oxts = slam_stack::kitti::loadOxtsFrames(paths_.oxts_root);
  if (!oxts.has_value() || oxts->size() != n) {
    return false;
  }
  oxts_frames_ = std::move(*oxts);

  windows_.clear();
  windows_.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    slam_stack::data_types::ScanWindow window;
    window.start = start_times[i];
    window.trigger = trigger_times[i];
    window.end = end_times[i];
    windows_.push_back(window);
  }

  metadata_loaded_ = true;
  return true;
}

std::size_t DataLoader::scanCount() const noexcept { return bin_paths_.size(); }

const std::vector<slam_stack::data_types::ScanWindow>& DataLoader::windows() const noexcept {
  return windows_;
}

std::optional<slam_stack::data_types::LidarScan> DataLoader::loadScan(uint32_t index) const {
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

  slam_stack::data_types::LidarScan scan;
  scan.index = index;
  scan.window = windows_[index];
  scan.oxts = oxts_frames_[index];
  scan.points.reserve(num_points);
  const double offset_rad = paths_.vertical_angle_offset_deg * std::numbers::pi / 180.0;
  for (std::size_t i = 0; i < num_points; ++i) {
    slam_stack::data_types::PointXYZ_I p;
    p.x = buf[i * 4 + 0];
    p.y = buf[i * 4 + 1];
    p.z = buf[i * 4 + 2];
    p.intensity = buf[i * 4 + 3];
    scan.points.push_back(offset_rad == 0.0 ? p : correctVerticalAngle(p, offset_rad));
  }
  return scan;
}

}  // namespace slam_stack::data_loader
