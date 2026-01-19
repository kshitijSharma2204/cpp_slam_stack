#include "DataLoader.hpp"

#include <algorithm>
#include <fstream>
#include <vector>

namespace slam_stack::data_loader {

DataLoader::DataLoader(std::string seq, const DatasetPaths& paths)
    : seq_id_{std::move(seq)}, paths_{paths} {}

bool DataLoader::parseTimes(const std::filesystem::path& times_file_path,
                            std::vector<data_types::Timestamp>& out_times) const {
  std::ifstream in(times_file_path);
  if (!in.is_open()) {
    return false;
  }

  out_times.clear();
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty()) {
      continue;
    }
    try {
      double seconds = std::stod(line);
      data_types::Timestamp t;
      t.val = std::chrono::nanoseconds(static_cast<int64_t>(seconds * 1'000'000'000.0));
      out_times.push_back(t);
    } catch (...) {
      return false;
    }
  }
  return true;
}

bool DataLoader::loadSequenceMetadata() {
  seq_metadata_.emplace();
  auto& metadata = *seq_metadata_;
  metadata.seq_id = seq_id_;
  metadata.calib_root = paths_.calib_root;
  metadata.poses_root = paths_.poses_root;
  metadata.velodyne_root = paths_.velodyne_root;

  const std::filesystem::path times_file_path =
      paths_.calib_root / "sequences" / seq_id_ / "times.txt";

  const std::filesystem::path bin_files_dir =
      metadata.velodyne_root / "sequences" / seq_id_ / "velodyne";

  if (!std::filesystem::exists(times_file_path)) {
    return false;
  }

  if (!std::filesystem::exists(bin_files_dir)) {
    return false;
  }

  if (!parseTimes(times_file_path, metadata.times)) {
    return false;
  }

  metadata.bin_paths.clear();

  for (const auto& entry : std::filesystem::directory_iterator(bin_files_dir)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    if (entry.path().extension() != ".bin") {
      continue;
    }
    metadata.bin_paths.push_back(entry.path());
  }
  std::sort(metadata.bin_paths.begin(), metadata.bin_paths.end());

  return metadata.times.size() == metadata.bin_paths.size();
}

const std::optional<data_types::SequenceMetadata>& DataLoader::metadata() const noexcept {
  return seq_metadata_;
}

std::optional<data_types::LidarScan> DataLoader::loadLidarScan(uint32_t index) const {
  if (!seq_metadata_) {
    return std::nullopt;
  }

  const auto& metadata = *seq_metadata_;

  if (index >= metadata.times.size() || index >= metadata.bin_paths.size()) {
    return std::nullopt;
  }

  const auto& bin_path = metadata.bin_paths[index];

  std::ifstream in(bin_path, std::ios::binary);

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

  data_types::LidarScan scan;
  scan.index = index;
  scan.t = metadata.times[index];
  scan.points.reserve(num_points);

  for (std::size_t i = 0; i < num_points; ++i) {
    data_types::PointXYZ_I p;
    p.x = buf[i * 4 + 0];
    p.y = buf[i * 4 + 1];
    p.z = buf[i * 4 + 2];
    p.intensity = buf[i * 4 + 3];
    scan.points.push_back(p);
  }
  return scan;
}
}  // namespace slam_stack::data_loader