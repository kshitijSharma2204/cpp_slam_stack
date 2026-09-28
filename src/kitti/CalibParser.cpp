#include "CalibParser.hpp"

#include <Eigen/Core>
#include <fstream>
#include <sstream>
#include <string>

namespace slam_stack::kitti {

namespace {

/// @brief Reads 9 row-major floats into a 3x3 matrix.
bool parseNineFloats(std::istringstream& iss, Eigen::Matrix3d& out) {
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      iss >> out(r, c);
    }
  }
  return !iss.fail();
}

bool parseThreeFloats(std::istringstream& iss, Eigen::Vector3d& out) {
  iss >> out(0) >> out(1) >> out(2);
  return !iss.fail();
}

}  // namespace

std::optional<Sophus::SE3d> parseRigidCalib(const std::filesystem::path& calib_file) {
  std::ifstream in(calib_file);
  if (!in.is_open()) {
    return std::nullopt;
  }

  bool has_r = false;
  bool has_t = false;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d T = Eigen::Vector3d::Zero();

  std::string line;
  while (std::getline(in, line)) {
    if (line.rfind("R:", 0) == 0) {
      std::istringstream iss(line.substr(2));
      if (!parseNineFloats(iss, R)) {
        return std::nullopt;
      }
      has_r = true;
    } else if (line.rfind("T:", 0) == 0) {
      std::istringstream iss(line.substr(2));
      if (!parseThreeFloats(iss, T)) {
        return std::nullopt;
      }
      has_t = true;
    }
  }

  if (!has_r || !has_t) {
    return std::nullopt;
  }

  Eigen::Matrix4d T_homogeneous = Eigen::Matrix4d::Identity();
  T_homogeneous.block<3, 3>(0, 0) = R;
  T_homogeneous.block<3, 1>(0, 3) = T;

  return Sophus::SE3d::fitToSE3(T_homogeneous);
}

}  // namespace slam_stack::kitti
