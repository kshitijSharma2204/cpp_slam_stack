#include "evaluation/TrajectoryIO.hpp"

#include <Eigen/Geometry>
#include <fstream>
#include <sstream>

namespace slam_stack::evaluation {

void writeKittiPoses(const std::vector<Sophus::SE3d>& poses, const std::filesystem::path& path) {
  std::ofstream out(path);
  for (const auto& pose : poses) {
    const Eigen::Matrix4d matrix = pose.matrix();
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 4; ++col) {
        if (row != 0 || col != 0) {
          out << ' ';
        }
        out << matrix(row, col);
      }
    }
    out << '\n';
  }
}

std::optional<std::vector<Sophus::SE3d>> loadKittiPoses(const std::filesystem::path& path) {
  std::ifstream in(path);
  if (!in.is_open()) {
    return std::nullopt;
  }

  std::vector<Sophus::SE3d> poses;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream line_stream(line);
    std::vector<double> values;
    double value = 0.0;
    while (line_stream >> value) {
      values.push_back(value);
    }
    if (values.size() != 12) {
      return std::nullopt;
    }

    Eigen::Matrix3d rotation;
    rotation << values[0], values[1], values[2], values[4], values[5], values[6], values[8],
        values[9], values[10];
    const Eigen::Vector3d translation{values[3], values[7], values[11]};

    // Build via a normalized quaternion rather than SE3d's direct rotation-matrix
    // constructor: that constructor asserts strict orthogonality, which text-truncated
    // KITTI pose values can occasionally miss by a hair.
    Eigen::Quaterniond quaternion(rotation);
    quaternion.normalize();
    poses.emplace_back(quaternion, translation);
  }
  return poses;
}

}  // namespace slam_stack::evaluation
