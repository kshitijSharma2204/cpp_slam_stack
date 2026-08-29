#include "RawTimestampParser.hpp"

#include <cctype>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <string>

namespace slam_stack::kitti_raw {

namespace {

/// @brief Parses "YYYY-MM-DD HH:MM:SS.fffffffff" into nanoseconds since Unix epoch.
/// @return true on success, false if the line does not match the expected shape.
bool parseLine(const std::string& line, std::chrono::nanoseconds& out_ns) {
  int year = 0;
  int month = 0;
  int day = 0;
  int hour = 0;
  int minute = 0;
  int second = 0;
  long fraction_digits_raw = 0;

  const int parsed = std::sscanf(line.c_str(), "%d-%d-%d %d:%d:%d.%9ld", &year, &month, &day,
                                  &hour, &minute, &second, &fraction_digits_raw);
  if (parsed != 7) {
    return false;
  }

  const auto dot_pos = line.find('.');
  if (dot_pos == std::string::npos) {
    return false;
  }
  std::size_t frac_len = 0;
  for (std::size_t i = dot_pos + 1;
       i < line.size() && std::isdigit(static_cast<unsigned char>(line[i])); ++i) {
    ++frac_len;
  }
  if (frac_len == 0 || frac_len > 9) {
    return false;
  }

  int64_t fraction_ns = fraction_digits_raw;
  for (std::size_t i = frac_len; i < 9; ++i) {
    fraction_ns *= 10;
  }

  std::tm tm{};
  tm.tm_year = year - 1900;
  tm.tm_mon = month - 1;
  tm.tm_mday = day;
  tm.tm_hour = hour;
  tm.tm_min = minute;
  tm.tm_sec = second;

  const std::time_t epoch_seconds = timegm(&tm);
  if (epoch_seconds == static_cast<std::time_t>(-1)) {
    return false;
  }

  out_ns = std::chrono::seconds(epoch_seconds) + std::chrono::nanoseconds(fraction_ns);
  return true;
}

}  // namespace

bool parseTimestampFile(const std::filesystem::path& path,
                        std::vector<slam_stack::data_types::RawTimestamp>& out_times) {
  std::ifstream in(path);
  if (!in.is_open()) {
    return false;
  }

  out_times.clear();
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty()) {
      continue;
    }
    std::chrono::nanoseconds ns{0};
    if (!parseLine(line, ns)) {
      return false;
    }
    slam_stack::data_types::RawTimestamp t;
    t.since_epoch = ns;
    out_times.push_back(t);
  }
  return true;
}

}  // namespace slam_stack::kitti_raw
