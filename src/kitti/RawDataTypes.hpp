/**
 * @file RawDataTypes.hpp
 * @author Kshitij Sharma
 * @brief Data structures for KITTI *raw* (non-deskewed) drive data: OXTS frames and
 * per-scan timing, as distinct from the already-deskewed odometry-benchmark types in
 * DataTypes.hpp.
 * @version 0.1
 * @date 2026-08-23
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <vector>

#include "kitti/DataTypes.hpp"

namespace slam_stack::data_types {

/// @struct RawTimestamp
/// @brief An absolute wall-clock instant (nanoseconds since Unix epoch), as recorded by
/// KITTI raw drives' `timestamps*.txt` files. Distinct from Timestamp, which is relative
/// to the start of a benchmark sequence.
struct RawTimestamp {
  std::chrono::nanoseconds since_epoch{0};  ///> Nanoseconds since Unix epoch.
};

/// @struct RawScanWindow
/// @brief The start/trigger/end instants of one raw Velodyne sweep. KITTI raw drives do
/// not carry a per-point timestamp; this window is what a deskew step interpolates
/// each point's capture time against, using its azimuth angle.
struct RawScanWindow {
  RawTimestamp start;    ///> Sweep start time.
  RawTimestamp trigger;  ///> Sweep trigger time (camera-sync reference point).
  RawTimestamp end;      ///> Sweep end time.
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

  RawTimestamp t;  ///> Instant this frame was recorded.
};

/// @struct RawLidarScan
/// @brief One raw (non-deskewed) Velodyne scan, paired with its scan-timing window and
/// the OXTS frame closest to it.
struct RawLidarScan {
  std::vector<PointXYZ_I> points;  ///> 3D points from this scan (x, y, z, reflectance).
  uint32_t index{0};               ///> Index of this scan in the drive.
  RawScanWindow window;            ///> Start/trigger/end timing for this sweep.
  OxtsFrame oxts;                  ///> OXTS frame associated with this scan.
};

}  // namespace slam_stack::data_types
