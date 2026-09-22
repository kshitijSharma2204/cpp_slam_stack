/**
 * @file visualize_odometry.cpp
 * @author Kshitij Sharma
 * @brief Runs the full replay pipeline over one KITTI raw drive, then replays the
 * result through an Open3D window: the map point cloud and trajectory line both grow
 * scan by scan, the same way KITTI odometry demo videos look.
 * @version 0.1
 * @date 2026-09-20
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <open3d/Open3D.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "config/ConfigReader.hpp"
#include "kitti/DataLoader.hpp"
#include "odometry/Odometry.hpp"
#include "odometry/PointUtils.hpp"
#include "odometry/VoxelDownsample.hpp"
#include "pipeline/PipelineRunner.hpp"
#include "pipeline/PipelineTypes.hpp"
#include "preprocessor/PreprocessorTypes.hpp"
#include "replay/ReplayClock.hpp"

namespace {

struct CliArgs {
  std::filesystem::path config_path;
  std::string sequence_id;
  std::size_t start_index{0};
  std::size_t end_index{0};
  int frame_delay_ms{30};
  bool raw_scan_mode{false};
  // nullopt = not explicitly passed; resolved per-mode in main() since the sensible
  // default differs: raw-scan mode defaults to a 20-50m ring, map mode to unbounded
  // (otherwise map mode would default to a sparse "donut" around the trajectory
  // instead of the full accumulated map).
  std::optional<double> raw_range_lower_m;
  std::optional<double> raw_range_upper_m;
  bool topdown_mode{false};
  double zoom_level{0.3};
  // Unbounded by default (no filtering) so existing invocations keep working unchanged
  // unless these are explicitly passed.
  double z_lower_m{-std::numeric_limits<double>::max()};
  double z_upper_m{std::numeric_limits<double>::max()};
};

void printUsage(const char* program_name) {
  std::cout << "Usage: " << program_name << " --config <path> --seq <id> [options]\n\n"
            << "Required:\n"
            << "  --config <path>     Path to dataset_config.json\n"
            << "  --seq <id>          Sequence id to look up in the config (e.g. 00)\n\n"
            << "Playback range:\n"
            << "  --start <index>     First scan index to process (default: 0)\n"
            << "  --end <index>       Last scan index, exclusive (default: 0 = whole sequence)\n"
            << "  --delay-ms <n>      Delay between rendered frames, in ms (default: 30)\n\n"
            << "Raw-scan mode (show each scan's raw points instead of the accumulated map,\n"
            << "revealing the Velodyne's per-ring \"concentric circle\" structure):\n"
            << "  --raw-scan          Enable raw-scan mode (default: off, shows accumulated map)\n\n"
            << "Distance-from-ego filter (drops points outside [--raw-range-ll, --raw-range-ul];\n"
            << "applies in both modes - sensor-local range in raw-scan mode, distance from that\n"
            << "scan's own ego position in map mode). Defaults differ by mode: raw-scan mode\n"
            << "defaults to 20-50m (unbounded would just show noise near the sensor); map mode\n"
            << "defaults to unbounded (unfiltered, the full accumulated map):\n"
            << "  --raw-range-ll <m>  Lower distance-from-ego cutoff (default: 20 raw-scan, 0 map)\n"
            << "  --raw-range-ul <m>  Upper distance-from-ego cutoff (default: 50 raw-scan,\n"
            << "                      unbounded map)\n\n"
            << "Height filter (drops points outside [--z-ll, --z-ul]; applies in both modes -\n"
            << "sensor-local Z in raw-scan mode, world Z in map mode. Unbounded/off by default;\n"
            << "e.g. --z-ll -1.4 drops most of the ground plane on this dataset - see the\n"
            << "z-percentile numbers this was based on):\n"
            << "  --z-ll <meters>     Lower Z cutoff (default: unbounded)\n"
            << "  --z-ul <meters>     Upper Z cutoff (default: unbounded)\n\n"
            << "Camera:\n"
            << "  --topdown           Lock the camera directly above the vehicle, looking down\n"
            << "  --zoom <0.02-2.0>   Camera distance when --topdown is set; smaller = closer\n"
            << "                      (default: 0.3)\n\n"
            << "  --help, -h          Show this message and exit\n";
}

/// @brief Overwrite the current terminal line with a tqdm-style progress bar.
void printProgress(std::size_t current, std::size_t total,
                   std::chrono::steady_clock::time_point start_time) {
  const double fraction = total > 0 ? static_cast<double>(current) / static_cast<double>(total) : 0.0;
  const int bar_width = 30;
  const int filled = static_cast<int>(fraction * bar_width);

  const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time);
  const double rate = elapsed.count() > 0 ? static_cast<double>(current) / elapsed.count() : 0.0;
  const double eta_s = rate > 0 ? static_cast<double>(total - current) / rate : 0.0;

  std::cout << "\r[";
  for (int i = 0; i < bar_width; ++i) {
    std::cout << (i < filled ? '#' : '-');
  }
  std::cout << "] " << current << "/" << total << " scans (" << static_cast<int>(fraction * 100)
            << "%) " << rate << " scans/s, ETA " << static_cast<int>(eta_s) << "s   " << std::flush;
}

/// @brief Map t in [0, 1] to a blue -> cyan -> green -> yellow -> red gradient (a
/// simple "jet"-style colormap).
Eigen::Vector3d jetColormap(double t) {
  t = std::clamp(t, 0.0, 1.0);

  if (t < 0.25) {
    const double s = t / 0.25;
    return {0.0, s, 1.0};
  }
  if (t < 0.5) {
    const double s = (t - 0.25) / 0.25;
    return {0.0, 1.0, 1.0 - s};
  }
  if (t < 0.75) {
    const double s = (t - 0.5) / 0.25;
    return {s, 1.0, 0.0};
  }
  const double s = (t - 0.75) / 0.25;
  return {1.0, 1.0 - s, 0.0};
}

/// @brief Color by discrete kBandWidthM-wide range bands rather than a continuous
/// gradient, so the Velodyne's per-ring "concentric circle" structure (each ring is a
/// near-constant range) reads as distinct rings instead of a smooth blur. `range` is
/// assumed already within [range_lower, range_upper].
Eigen::Vector3d rangeToBandedColor(double range, double range_lower, double range_upper) {
  constexpr double kBandWidthM = 5.0;
  const int num_bands =
      std::max(1, static_cast<int>(std::ceil((range_upper - range_lower) / kBandWidthM)));
  const int band_index =
      std::clamp(static_cast<int>((range - range_lower) / kBandWidthM), 0, num_bands - 1);
  const double t = num_bands > 1
                       ? static_cast<double>(band_index) / static_cast<double>(num_bands - 1)
                       : 0.0;
  return jetColormap(t);
}

std::optional<CliArgs> parseArgs(int argc, char** argv) {
  CliArgs args;
  for (int i = 1; i < argc; ++i) {
    const std::string flag = argv[i];
    auto next_value = [&]() -> std::optional<std::string> {
      if (i + 1 >= argc) {
        return std::nullopt;
      }
      return std::string(argv[++i]);
    };

    if (flag == "--config") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.config_path = *value;
    } else if (flag == "--seq") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.sequence_id = *value;
    } else if (flag == "--start") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.start_index = std::stoul(*value);
    } else if (flag == "--end") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.end_index = std::stoul(*value);
    } else if (flag == "--delay-ms") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.frame_delay_ms = std::stoi(*value);
    } else if (flag == "--raw-scan") {
      args.raw_scan_mode = true;
    } else if (flag == "--raw-range-ll") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.raw_range_lower_m = std::stod(*value);
    } else if (flag == "--raw-range-ul") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.raw_range_upper_m = std::stod(*value);
    } else if (flag == "--topdown") {
      args.topdown_mode = true;
    } else if (flag == "--zoom") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.zoom_level = std::stod(*value);
    } else if (flag == "--z-ll") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.z_lower_m = std::stod(*value);
    } else if (flag == "--z-ul") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.z_upper_m = std::stod(*value);
    } else {
      return std::nullopt;
    }
  }

  if (args.config_path.empty() || args.sequence_id.empty()) {
    return std::nullopt;
  }
  return args;
}

}  // namespace

int main(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) {
    const std::string flag = argv[i];
    if (flag == "--help" || flag == "-h") {
      printUsage(argv[0]);
      return EXIT_SUCCESS;
    }
  }

  const auto args = parseArgs(argc, argv);
  if (!args) {
    printUsage(argv[0]);
    return EXIT_FAILURE;
  }

  const auto dataset_paths =
      slam_stack::config::readDatasetPaths(args->config_path, args->sequence_id);
  if (!dataset_paths) {
    std::cerr << "Failed to read dataset paths for sequence " << args->sequence_id << " from "
              << args->config_path << "\n";
    return EXIT_FAILURE;
  }

  slam_stack::data_loader::DataLoader loader(*dataset_paths);
  slam_stack::replay::ReplayClock clock(100000.0);  // as-fast-as-possible; playback is replayed

  const slam_stack::pipeline::PipelineParams pipeline_params{64, args->start_index,
                                                              args->end_index};
  const slam_stack::preprocessor::PreprocessorParams preprocessor_params{
      /*min_r=*/1.0f,
      /*max_r=*/slam_stack::odometry::kSensorMaxRange,
      /*vox_size=*/0.0f,
      /*reject_invalid=*/true,
      /*reject_out_of_range=*/true,
      /*enable_downsampling=*/false};
  const slam_stack::odometry::OdometryParams odometry_params{
      /*voxel_size=*/slam_stack::odometry::kBaseVoxelSize,
      /*max_range=*/slam_stack::odometry::kSensorMaxRange,
      /*min_threshold=*/0.1f};

  // Figure out how many scans this run will cover, for the progress bar's denominator.
  std::size_t total_scans = 0;
  if (loader.loadSequenceMetadata()) {
    const std::size_t sequence_end =
        args->end_index != 0 ? std::min<std::size_t>(args->end_index, loader.scanCount())
                             : loader.scanCount();
    total_scans = sequence_end > args->start_index ? sequence_end - args->start_index : 0;
  }

  std::cout << "Running odometry over the drive...\n";
  slam_stack::pipeline::PipelineRunner runner(loader, clock, pipeline_params, preprocessor_params,
                                              odometry_params);
  const auto run_start = std::chrono::steady_clock::now();
  runner.start();
  while (true) {
    const auto stats = runner.stats();
    printProgress(stats.processed_scans, total_scans, run_start);
    if (stats.stop_reason != slam_stack::pipeline::PipelineStopReason::kRunning &&
        stats.stop_reason != slam_stack::pipeline::PipelineStopReason::kNotStarted) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
  runner.join();
  std::cout << "\n";

  const auto& trajectory = runner.trajectory();
  const auto& map_updates = runner.mapUpdates();
  const auto& raw_scans = runner.rawScans();
  std::cout << "Processed " << trajectory.size() << " scans. Opening viewer...\n";

  if (trajectory.empty()) {
    std::cerr << "No scans processed - nothing to visualize.\n";
    return EXIT_FAILURE;
  }

  const bool raw_mode = args->raw_scan_mode;

  open3d::visualization::Visualizer visualizer;
  visualizer.CreateVisualizerWindow("slam_stack: KISS-ICP odometry", 1280, 800);
  visualizer.GetRenderOption().background_color_ =
      raw_mode ? Eigen::Vector3d(0.0, 0.0, 0.0) : Eigen::Vector3d(0.45, 0.45, 0.45);
  visualizer.GetRenderOption().line_width_ = 5.0;

  const Eigen::Vector3d kMapColor{0.95, 0.95, 0.95};  // obstacles: white on gray freespace
  const Eigen::Vector3d kTrajectoryColor{0.85, 0.1, 0.1};
  const double range_lower = args->raw_range_lower_m.value_or(raw_mode ? 20.0 : 0.0);
  const double range_upper =
      args->raw_range_upper_m.value_or(raw_mode ? 50.0 : std::numeric_limits<double>::max());
  const double range_lower_squared = range_lower * range_lower;
  const double range_upper_squared = range_upper * range_upper;
  const double z_lower = args->z_lower_m;
  const double z_upper = args->z_upper_m;

  auto map_cloud = std::make_shared<open3d::geometry::PointCloud>();
  auto trajectory_line = std::make_shared<open3d::geometry::LineSet>();

  // In raw-scan mode, replace map_cloud's contents each frame with just that scan's
  // raw points within [range_lower, range_upper] of the sensor (transformed into world
  // frame at the current pose) - this reveals the Velodyne's per-ring "concentric
  // circle" structure, which the accumulated/downsampled map deliberately discards.
  auto setRawScanFrame = [&](std::size_t i) {
    map_cloud->points_.clear();
    map_cloud->colors_.clear();
    for (const auto& point : raw_scans[i]) {
      const double range_squared =
          static_cast<double>(point.x) * point.x + static_cast<double>(point.y) * point.y +
          static_cast<double>(point.z) * point.z;
      if (range_squared < range_lower_squared || range_squared > range_upper_squared) {
        continue;
      }
      if (point.z < z_lower || point.z > z_upper) {
        continue;
      }
      const auto world_point = slam_stack::odometry::transformPoint(point, trajectory[i]);
      map_cloud->points_.push_back(slam_stack::odometry::toEigenVector3d(world_point));
      map_cloud->colors_.push_back(
          rangeToBandedColor(std::sqrt(range_squared), range_lower, range_upper));
    }
  };

  // Adds one map-mode scan's points to map_cloud, applying the same height and
  // distance-from-ego filters as raw-scan mode. Points here are already in world frame
  // (unlike raw-scan mode's sensor-local points), so "distance from ego" is measured
  // against that scan's own ego position, not a fixed origin.
  auto appendMapPoints = [&](const std::vector<slam_stack::data_types::PointXYZ_I>& points,
                            const Eigen::Vector3d& ego_position) {
    for (const auto& point : points) {
      if (point.z < z_lower || point.z > z_upper) {
        continue;
      }
      const auto world_point = slam_stack::odometry::toEigenVector3d(point);
      const double range_squared = (world_point - ego_position).squaredNorm();
      if (range_squared < range_lower_squared || range_squared > range_upper_squared) {
        continue;
      }
      map_cloud->points_.push_back(world_point);
      map_cloud->colors_.push_back(kMapColor);
    }
  };

  // Seed both geometries with the first scan's data before AddGeometry(): adding an
  // empty PointCloud/LineSet triggers Open3D warnings and can leave the LineSet shader
  // permanently unbound, so frame 0 is applied here rather than inside the loop below.
  if (raw_mode) {
    setRawScanFrame(0);
  } else {
    appendMapPoints(map_updates[0], trajectory[0].translation());
  }
  trajectory_line->points_.push_back(trajectory[0].translation());

  // A height/range filter can leave frame 0 with zero surviving points, so map_cloud's
  // AddGeometry() is deferred until it actually has something - the same
  // empty-geometry issue seeding above avoids, just reachable a different way now.
  bool map_added = false;
  if (!map_cloud->points_.empty()) {
    visualizer.AddGeometry(map_cloud);
    map_added = true;
  }
  visualizer.AddGeometry(trajectory_line);
  visualizer.ResetViewPoint(true);

  if (args->topdown_mode) {
    // front_ points from the lookat point toward the camera eye (verified against
    // Open3D's ViewControl.cpp: eye_ = lookat_ + front_ * distance_), so (0,0,1) places
    // the camera directly above, looking straight down. zoom_ is proportional to camera
    // distance (smaller = closer), clamped to Open3D's [0.02, 2.0] range.
    auto& view = visualizer.GetViewControl();
    view.SetFront(Eigen::Vector3d(0.0, 0.0, 1.0));
    view.SetUp(Eigen::Vector3d(1.0, 0.0, 0.0));
    view.SetLookat(trajectory[0].translation());
    view.SetZoom(args->zoom_level);
  }

  constexpr std::size_t kRefitEveryNFrames = 20;
  // UpdateGeometry() re-uploads the ENTIRE point cloud to the GPU, not just new points,
  // so calling it every frame makes total playback cost grow quadratically with scan
  // count. Only the map cloud is throttled - the trajectory line stays tiny (one point
  // per scan) so updating it every frame is cheap and keeps it visibly smooth. Raw-scan
  // mode replaces rather than accumulates, so its per-frame cost stays small and
  // constant - no throttling needed there.
  constexpr std::size_t kMapUpdateEveryNFrames = 5;
  // map_updates[i] is every point *attempted* for insertion that scan, before VoxelMap's
  // own N_max-per-voxel cap filters them - consecutive scans overlap heavily, so the
  // displayed cloud would otherwise grow far denser than the actual bounded map. Voxel
  // downsampling it back down periodically keeps display density (and memory) in check.
  const double kDisplayVoxelSize =
      static_cast<double>(slam_stack::odometry::kBaseVoxelSize * slam_stack::odometry::kMapVoxelScale);
  constexpr std::size_t kMaxDisplayPoints = 500'000;
  for (std::size_t i = 1; i < trajectory.size(); ++i) {
    if (raw_mode) {
      setRawScanFrame(i);
    } else {
      appendMapPoints(map_updates[i], trajectory[i].translation());
      if (map_cloud->points_.size() > kMaxDisplayPoints) {
        auto downsampled = map_cloud->VoxelDownSample(kDisplayVoxelSize);
        map_cloud->points_ = downsampled->points_;
        map_cloud->colors_ = downsampled->colors_;
      }
    }

    const Eigen::Vector3d position = trajectory[i].translation();
    trajectory_line->points_.push_back(position);
    trajectory_line->lines_.emplace_back(static_cast<int>(i - 1), static_cast<int>(i));
    trajectory_line->colors_.push_back(kTrajectoryColor);

    if (!map_added && !map_cloud->points_.empty()) {
      visualizer.AddGeometry(map_cloud, /*reset_bounding_box=*/false);
      map_added = true;
    }
    const bool is_last_frame = (i == trajectory.size() - 1);
    if (map_added && (raw_mode || i % kMapUpdateEveryNFrames == 0 || is_last_frame)) {
      visualizer.UpdateGeometry(map_cloud);
    }
    visualizer.UpdateGeometry(trajectory_line);
    if (args->topdown_mode) {
      // Track the ego position every frame - SetLookat() is cheap (no GPU re-upload),
      // unlike ResetViewPoint(), and this keeps the locked top-down orientation/zoom
      // instead of resetting them to fit the whole scene.
      visualizer.GetViewControl().SetLookat(position);
    } else if (i % kRefitEveryNFrames == 0) {
      // The trajectory can grow well beyond the initial framing (KITTI drives span
      // hundreds of meters), so periodically re-center/zoom to keep it all in view.
      visualizer.ResetViewPoint(true);
    }
    if (!visualizer.PollEvents()) {
      break;  // window was closed
    }
    visualizer.UpdateRender();
    std::this_thread::sleep_for(std::chrono::milliseconds(args->frame_delay_ms));
  }

  if (!args->topdown_mode) {
    visualizer.ResetViewPoint(true);
  }
  std::cout << "Playback complete. Close the window to exit.\n";
  visualizer.Run();
  visualizer.DestroyVisualizerWindow();
  return EXIT_SUCCESS;
}
