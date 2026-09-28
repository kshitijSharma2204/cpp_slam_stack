#include "OxtsLoader.hpp"

#include <algorithm>
#include <fstream>
#include <sstream>

#include "kitti/TimestampParser.hpp"

namespace slam_stack::kitti {

namespace {

/// @brief Parses one whitespace-separated OXTS data line into a frame.
bool parseOxtsLine(const std::string& line, slam_stack::data_types::OxtsFrame& out) {
  std::istringstream iss(line);
  double navstat = 0;
  double numsats = 0;
  double posmode = 0;
  double velmode = 0;
  double orimode = 0;

  iss >> out.lat >> out.lon >> out.alt >> out.roll >> out.pitch >> out.yaw >> out.vn >>
      out.ve >> out.vf >> out.vl >> out.vu >> out.ax >> out.ay >> out.az >> out.af >>
      out.al >> out.au >> out.wx >> out.wy >> out.wz >> out.wf >> out.wl >> out.wu >>
      out.pos_accuracy >> out.vel_accuracy >> navstat >> numsats >> posmode >> velmode >>
      orimode;

  if (iss.fail()) {
    return false;
  }

  out.navstat = static_cast<int32_t>(navstat);
  out.numsats = static_cast<int32_t>(numsats);
  out.posmode = static_cast<int32_t>(posmode);
  out.velmode = static_cast<int32_t>(velmode);
  out.orimode = static_cast<int32_t>(orimode);
  return true;
}

}  // namespace

std::optional<std::vector<slam_stack::data_types::OxtsFrame>> loadOxtsFrames(
    const std::filesystem::path& oxts_root) {
  const std::filesystem::path data_dir = oxts_root / "data";
  const std::filesystem::path timestamps_file = oxts_root / "timestamps.txt";

  if (!std::filesystem::exists(data_dir) || !std::filesystem::exists(timestamps_file)) {
    return std::nullopt;
  }

  std::vector<std::filesystem::path> data_paths;
  for (const auto& entry : std::filesystem::directory_iterator(data_dir)) {
    if (entry.is_regular_file() && entry.path().extension() == ".txt") {
      data_paths.push_back(entry.path());
    }
  }
  std::sort(data_paths.begin(), data_paths.end());

  std::vector<slam_stack::data_types::Timestamp> timestamps;
  if (!parseTimestampFile(timestamps_file, timestamps)) {
    return std::nullopt;
  }

  if (timestamps.size() != data_paths.size()) {
    return std::nullopt;
  }

  std::vector<slam_stack::data_types::OxtsFrame> frames;
  frames.reserve(data_paths.size());

  for (std::size_t i = 0; i < data_paths.size(); ++i) {
    std::ifstream in(data_paths[i]);
    if (!in.is_open()) {
      return std::nullopt;
    }
    std::string line;
    if (!std::getline(in, line)) {
      return std::nullopt;
    }

    slam_stack::data_types::OxtsFrame frame;
    if (!parseOxtsLine(line, frame)) {
      return std::nullopt;
    }
    frame.t = timestamps[i];
    frames.push_back(frame);
  }

  return frames;
}

}  // namespace slam_stack::kitti
