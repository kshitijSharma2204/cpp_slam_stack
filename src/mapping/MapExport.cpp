#include "mapping/MapExport.hpp"

#include <array>
#include <bit>
#include <fstream>

#include "odometry/PointUtils.hpp"

namespace slam_stack::mapping {

static_assert(std::endian::native == std::endian::little, "PLY header declares little endian");

bool writeMapPly(const std::vector<Keyframe>& keyframes, const std::vector<Sophus::SE3d>& poses,
                 const std::filesystem::path& path) {
  if (keyframes.size() != poses.size()) {
    return false;
  }
  std::size_t count = 0;
  for (const auto& keyframe : keyframes) {
    count += keyframe.points.size();
  }

  std::ofstream out(path, std::ios::binary);
  out << "ply\nformat binary_little_endian 1.0\nelement vertex " << count
      << "\nproperty float x\nproperty float y\nproperty float z\nproperty float intensity\n"
         "end_header\n";
  for (std::size_t i = 0; i < keyframes.size(); ++i) {
    for (const auto& point : keyframes[i].points) {
      const auto world = odometry::transformPoint(point, poses[i]);
      const std::array<float, 4> values{world.x, world.y, world.z, world.intensity};
      out.write(reinterpret_cast<const char*>(values.data()), sizeof(values));
    }
  }
  out.flush();
  return out.good();
}

}  // namespace slam_stack::mapping
