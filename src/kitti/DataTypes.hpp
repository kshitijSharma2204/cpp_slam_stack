/**
 * @file DataTypes.hpp
 * @author Kshitij Sharma
 * @brief Contains data structure definitions for KITTI drive data: points, per-scan
 * timing, OXTS (GPS/IMU) frames, and lidar scans.
 * @version 0.1
 * @date 2025-12-15
 *
 * @copyright Copyright (c) 2025
 *
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <vector>

namespace slam_stack::data_types {

/// @struct PointXYZ_I
/// @brief Represents a 3D point with intensity information from LiDAR.
struct PointXYZ_I {
  float x{0};          ///> Cartesian X coordinate of the point.
  float y{0};          ///> Cartesian Y coordinate of the point.
  float z{0};          ///> Cartesian Z coordinate of the point.
  float intensity{0};  ///> Intensity value associated with the point.
};

/// @struct Timestamp
/// @brief An absolute wall-clock instant (nanoseconds since Unix epoch), as recorded by
/// KITTI drives' `timestamps*.txt` files.
struct Timestamp {
  std::chrono::nanoseconds since_epoch{0};  ///> Nanoseconds since Unix epoch.
};

/// @struct ScanWindow
/// @brief The start/trigger/end instants of one Velodyne sweep. KITTI drives do not
/// carry a per-point timestamp; this window is what a deskew step interpolates each
/// point's capture time against, using its azimuth angle.
struct ScanWindow {
  Timestamp start;    ///> Sweep start time.
  Timestamp trigger;  ///> Sweep trigger time (camera-sync reference point).
  Timestamp end;      ///> Sweep end time.
};

/// @struct OxtsFrame
/// @brief One GPS/IMU (OXTS) reading, in the field order documented by KITTI's
/// `oxts/dataformat.txt`.
struct OxtsFrame {
  double lat{0};  ///> Latitude (deg).
  double lon{0};  ///> Longitude (deg).
  double alt{0};  ///> Altitude (m).

  double roll{0};   ///> Roll angle (rad).
  double pitch{0};  ///> Pitch angle (rad).
  double yaw{0};    ///> Heading (rad).

  double vn{0};  ///> Velocity towards north (m/s).
  double ve{0};  ///> Velocity towards east (m/s).
  double vf{0};  ///> Forward velocity (m/s).
  double vl{0};  ///> Leftward velocity (m/s).
  double vu{0};  ///> Upward velocity (m/s).

  double ax{0};  ///> Acceleration, vehicle-front x (m/s^2).
  double ay{0};  ///> Acceleration, vehicle-left y (m/s^2).
  double az{0};  ///> Acceleration, vehicle-top z (m/s^2).
  double af{0};  ///> Forward acceleration (m/s^2).
  double al{0};  ///> Leftward acceleration (m/s^2).
  double au{0};  ///> Upward acceleration (m/s^2).

  double wx{0};  ///> Angular rate around x (rad/s).
  double wy{0};  ///> Angular rate around y (rad/s).
  double wz{0};  ///> Angular rate around z (rad/s).
  double wf{0};  ///> Angular rate around forward axis (rad/s).
  double wl{0};  ///> Angular rate around leftward axis (rad/s).
  double wu{0};  ///> Angular rate around upward axis (rad/s).

  double pos_accuracy{0};  ///> Position accuracy, north/east (m).
  double vel_accuracy{0};  ///> Velocity accuracy, north/east (m/s).

  int32_t navstat{0};  ///> Navigation status.
  int32_t numsats{0};  ///> Number of tracked satellites.
  int32_t posmode{0};  ///> Position mode.
  int32_t velmode{0};  ///> Velocity mode.
  int32_t orimode{0};  ///> Orientation mode.

  Timestamp t;  ///> Instant this frame was recorded.
};

/// @struct LidarScan
/// @brief One Velodyne scan, paired with its scan-timing window and the OXTS frame
/// closest to it.
struct LidarScan {
  std::vector<PointXYZ_I> points;  ///> 3D points from this scan (x, y, z, reflectance).
  uint32_t index{0};               ///> Index of this scan in the drive.
  ScanWindow window;                ///> Start/trigger/end timing for this sweep.
  OxtsFrame oxts;                   ///> OXTS frame associated with this scan.
};

}  // namespace slam_stack::data_types
