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
#include <deque>
#include <iostream>
#include <limits>
#include <memory>
#include <numbers>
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

/// @brief Which of the three point sources drives map_cloud each frame.
enum class RenderMode {
  kAccumulatedMap,  ///< KISS-ICP's own map_updates_ (already voxel-downsampled).
  kRawScan,         ///< One scan's raw points, replacing the cloud each frame.
  kDenseMap,        ///< raw_scans_ accumulated across frames, own voxel cap.
};

struct CliArgs {
  std::filesystem::path config_path;
  std::string sequence_id;
  std::size_t start_index{0};
  std::size_t end_index{0};
  int frame_delay_ms{30};
  bool raw_scan_mode{false};
  bool dense_map_mode{false};
  // Visualization-only density cap for dense-map mode, deliberately decoupled from
  // KISS-ICP's own registration voxel size (kBaseVoxelSize * kMapVoxelScale) - the
  // whole point of this mode is to keep far more raw detail than the computational
  // map needs, so it should never silently inherit that coarser resolution.
  double dense_voxel_size_m{0.15};
  // nullopt = unbounded (keep the whole map/dense-map, current default behavior). When
  // set, only the last N scans' worth of points stay displayed - a sliding window, not
  // a density cap; older scans are dropped outright rather than downsampled away. Has
  // no effect in raw-scan mode, which already shows only one scan at a time. Raw CLI
  // string, not yet resolved: accepts either an absolute count ("250") or a percentage
  // of however many scans this run actually processes ("50%") - resolution happens in
  // main() once that count is known, and either form is clamped to it, so asking for
  // more history than the run has (e.g. 500 on a 300-scan run) just keeps everything.
  std::optional<std::string> history_arg;
  // nullopt = not explicitly passed; resolved per-mode in main() since the sensible
  // default differs: raw-scan mode defaults to a 20-50m ring, the other two modes to
  // unbounded (otherwise they'd default to a sparse "donut" around the trajectory
  // instead of the full accumulated scene).
  std::optional<double> raw_range_lower_m;
  std::optional<double> raw_range_upper_m;
  bool topdown_mode{false};
  double zoom_level{0.3};
  // Unbounded by default (no filtering) so existing invocations keep working unchanged
  // unless these are explicitly passed.
  double z_lower_m{-std::numeric_limits<double>::max()};
  double z_upper_m{std::numeric_limits<double>::max()};
  double point_size{5.0};      // Open3D's own POINT_SIZE_DEFAULT, so unset means unchanged.
  bool map_flat_color{false};  // opt out of accumulated-map mode's default height colormap
  bool chase_mode{false};      // camera at the ego position, facing the direction of travel
  bool angle_mode{false};      // elevated 3/4 view: behind and above, tilted down
  double tilt_deg{35.0};       // --angle's elevation: 0 = level with --chase, 90 = --topdown
};

void printUsage(const char* program_name) {
  std::cout
      << "Usage: " << program_name << " --config <path> --seq <id> [options]\n\n"
      << "Required:\n"
      << "  --config <path>     Path to dataset_config.json\n"
      << "  --seq <id>          Sequence id to look up in the config (e.g. 00)\n\n"
      << "Playback range:\n"
      << "  --start <index>     First scan index to process (default: 0)\n"
      << "  --end <index>       Last scan index, exclusive (default: 0 = whole sequence)\n"
      << "  --delay-ms <n>      Delay between rendered frames, in ms (default: 30)\n\n"
      << "Render mode (mutually exclusive; default shows KISS-ICP's own accumulated map,\n"
      << "colored by height - a jet gradient over the 2nd-98th Z percentile of the whole\n"
      << "map, computed once upfront so the scale is consistent across the full run):\n"
      << "  --raw-scan          One scan's raw points, replacing the cloud each frame -\n"
      << "                      reveals the Velodyne's per-ring \"concentric circle\"\n"
      << "                      structure that the map deliberately downsamples away.\n"
      << "  --dense-map         raw_scans_ accumulated across frames at --dense-voxel\n"
      << "                      resolution, independent of KISS-ICP's own (coarser)\n"
      << "                      registration voxel size - denser-looking map, same poses.\n"
      << "  --map-flat          Accumulated-map mode only: flat white-on-gray instead of\n"
      << "                      the height colormap.\n"
      << "  --dense-voxel <m>   Visualization-only voxel cap for --dense-map (default: 0.15)\n"
      << "  --history <n|p%>    Keep only the last n scans (or the last p% of however many\n"
      << "                      scans this run processes) on screen; map/dense-map modes\n"
      << "                      only. Clamped to the actual scan count either way, so\n"
      << "                      asking for more than exists just keeps everything.\n"
      << "                      (default: unbounded, keep everything)\n\n"
      << "Distance-from-ego filter (drops points outside [--raw-range-ll, --raw-range-ul];\n"
      << "applies in all modes - sensor-local range in raw-scan/dense-map mode, distance\n"
      << "from that scan's own ego position in accumulated-map mode). Defaults differ:\n"
      << "raw-scan defaults to 20-50m (unbounded would just show noise near the sensor);\n"
      << "the other two default to unbounded (the full accumulated scene):\n"
      << "  --raw-range-ll <m>  Lower distance-from-ego cutoff (default: 20 raw-scan, 0 else)\n"
      << "  --raw-range-ul <m>  Upper distance-from-ego cutoff (default: 50 raw-scan,\n"
      << "                      unbounded else)\n\n"
      << "Height filter (drops points outside [--z-ll, --z-ul]; applies in all modes -\n"
      << "sensor-local Z in raw-scan/dense-map mode, world Z in accumulated-map mode.\n"
      << "Unbounded/off by default; e.g. --z-ll -1.4 drops most of the ground plane on\n"
      << "this dataset - see the z-percentile numbers this was based on. Note this also\n"
      << "removes the concentric-ring pattern in raw-scan/dense-map mode, since that\n"
      << "pattern comes from ground returns):\n"
      << "  --z-ll <meters>     Lower Z cutoff (default: unbounded)\n"
      << "  --z-ul <meters>     Upper Z cutoff (default: unbounded)\n\n"
      << "Rendering:\n"
      << "  --point-size <n>    GL point size (default: 5, Open3D's own default)\n\n"
      << "Camera (mutually exclusive; precedence --topdown > --chase > --angle):\n"
      << "  --topdown           Lock the camera directly above the vehicle, looking down\n"
      << "  --chase             Camera at the ego position, facing the direction of\n"
      << "                      travel (computed from consecutive estimated poses) -\n"
      << "                      \"riding in the car\" rather than a bird's-eye view\n"
      << "  --angle             Elevated 3/4 view: behind and above the vehicle, tilted\n"
      << "                      down toward it - between --chase and --topdown\n"
      << "  --tilt-deg <0-90>   --angle's elevation angle; 0 is level with --chase, 90\n"
      << "                      is straight down like --topdown (default: 35)\n"
      << "  --zoom <0.02-2.0>   Camera distance for any mode above; smaller = closer\n"
      << "                      (default: 0.3)\n\n"
      << "  --help, -h          Show this message and exit\n";
}

/// @brief Overwrite the current terminal line with a tqdm-style progress bar.
void printProgress(std::size_t current, std::size_t total,
                   std::chrono::steady_clock::time_point start_time) {
  const double fraction =
      total > 0 ? static_cast<double>(current) / static_cast<double>(total) : 0.0;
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

/// @brief Color by continuous distance-from-ego, normalized against
/// [range_lower, range_upper]. `range` is assumed already within that interval.
Eigen::Vector3d rangeToColor(double range, double range_lower, double range_upper) {
  const double t =
      range_upper > range_lower ? (range - range_lower) / (range_upper - range_lower) : 0.0;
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
    } else if (flag == "--dense-map") {
      args.dense_map_mode = true;
    } else if (flag == "--map-flat") {
      args.map_flat_color = true;
    } else if (flag == "--dense-voxel") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.dense_voxel_size_m = std::stod(*value);
    } else if (flag == "--point-size") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.point_size = std::stod(*value);
    } else if (flag == "--history") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.history_arg = *value;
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
    } else if (flag == "--chase") {
      args.chase_mode = true;
    } else if (flag == "--angle") {
      args.angle_mode = true;
    } else if (flag == "--tilt-deg") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.tilt_deg = std::stod(*value);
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

  // Resolve --history now that the actual scan count is known: a trailing '%' means
  // percentage-of-total, otherwise it's an absolute scan count. Either way, clamp to
  // the real count so asking for more history than exists (e.g. 500 on a 300-scan run)
  // just keeps everything instead of silently doing nothing or erroring.
  std::size_t history_limit = 0;
  if (args->history_arg) {
    const std::string& raw = *args->history_arg;
    double requested = 0.0;
    if (!raw.empty() && raw.back() == '%') {
      const double pct = std::stod(raw.substr(0, raw.size() - 1));
      requested = pct / 100.0 * static_cast<double>(trajectory.size());
    } else {
      requested = std::stod(raw);
    }
    history_limit = std::min<std::size_t>(static_cast<std::size_t>(std::max(0.0, requested)),
                                          trajectory.size());
  }

  const RenderMode mode = args->raw_scan_mode    ? RenderMode::kRawScan
                          : args->dense_map_mode ? RenderMode::kDenseMap
                                                 : RenderMode::kAccumulatedMap;
  const bool raw_mode = (mode == RenderMode::kRawScan);
  const bool dense_mode = (mode == RenderMode::kDenseMap);

  open3d::visualization::Visualizer visualizer;
  visualizer.CreateVisualizerWindow("slam_stack: KISS-ICP odometry", 1280, 800);
  visualizer.GetRenderOption().background_color_ =
      (raw_mode || dense_mode) ? Eigen::Vector3d(0.0, 0.0, 0.0) : Eigen::Vector3d(0.45, 0.45, 0.45);
  visualizer.GetRenderOption().line_width_ = 5.0;
  visualizer.GetRenderOption().point_size_ = args->point_size;

  const Eigen::Vector3d kMapColor{0.95, 0.95, 0.95};  // obstacles: white on gray freespace
  const Eigen::Vector3d kTrajectoryColor{0.85, 0.1, 0.1};
  const double range_lower = args->raw_range_lower_m.value_or(raw_mode ? 20.0 : 0.0);
  const double range_upper =
      args->raw_range_upper_m.value_or(raw_mode ? 50.0 : std::numeric_limits<double>::max());
  const double range_lower_squared = range_lower * range_lower;
  const double range_upper_squared = range_upper * range_upper;
  const double z_lower = args->z_lower_m;
  const double z_upper = args->z_upper_m;

  // Accumulated-map mode's default height colormap: 2nd/98th percentile of every
  // map_updates_ Z value, computed once upfront (not per-frame) so the color scale is
  // consistent across the whole run regardless of --history windowing later. Percentile
  // rather than true min/max for the same reason as the raw-scan range filter's
  // percentile-based bounds used earlier: a handful of outlier-height points would
  // otherwise stretch the range so far that most points compress into one color band.
  const bool map_colormap = (mode == RenderMode::kAccumulatedMap) && !args->map_flat_color;
  double map_z_lower = 0.0;
  double map_z_upper = 1.0;
  if (map_colormap) {
    std::vector<float> all_z;
    for (const auto& scan_points : map_updates) {
      for (const auto& point : scan_points) {
        all_z.push_back(point.z);
      }
    }
    if (!all_z.empty()) {
      std::sort(all_z.begin(), all_z.end());
      map_z_lower = all_z[static_cast<std::size_t>(0.02 * static_cast<double>(all_z.size()))];
      map_z_upper = all_z[static_cast<std::size_t>(0.98 * static_cast<double>(all_z.size() - 1))];
    }
  }

  auto map_cloud = std::make_shared<open3d::geometry::PointCloud>();
  auto trajectory_line = std::make_shared<open3d::geometry::LineSet>();

  // Sliding-window history (map/dense-map modes, when --history is set): one batch per
  // scan, oldest dropped outright once the window is full - a hard cutoff by scan, not
  // a density reduction, so it stays independent of the voxel-cap safety valve below.
  std::deque<std::vector<Eigen::Vector3d>> history_points;
  std::deque<std::vector<Eigen::Vector3d>> history_colors;

  auto rebuildMapCloudFromHistory = [&]() {
    map_cloud->points_.clear();
    map_cloud->colors_.clear();
    for (const auto& batch : history_points) {
      map_cloud->points_.insert(map_cloud->points_.end(), batch.begin(), batch.end());
    }
    for (const auto& batch : history_colors) {
      map_cloud->colors_.insert(map_cloud->colors_.end(), batch.begin(), batch.end());
    }
  };

  // Adds one scan's already-filtered/colored points either straight onto map_cloud
  // (history_limit == 0, today's unbounded-accumulation behavior) or through the
  // sliding window above.
  auto addScanBatch = [&](std::vector<Eigen::Vector3d> points,
                          std::vector<Eigen::Vector3d> colors) {
    if (history_limit == 0) {
      map_cloud->points_.insert(map_cloud->points_.end(), points.begin(), points.end());
      map_cloud->colors_.insert(map_cloud->colors_.end(), colors.begin(), colors.end());
      return;
    }
    history_points.push_back(std::move(points));
    history_colors.push_back(std::move(colors));
    while (history_points.size() > history_limit) {
      history_points.pop_front();
      history_colors.pop_front();
    }
    rebuildMapCloudFromHistory();
  };

  // In raw-scan mode, replace map_cloud's contents each frame with just that scan's
  // raw points within [range_lower, range_upper] of the sensor (transformed into world
  // frame at the current pose) - this reveals the Velodyne's per-ring "concentric
  // circle" structure, which the accumulated/downsampled map deliberately discards.
  auto setRawScanFrame = [&](std::size_t i) {
    map_cloud->points_.clear();
    map_cloud->colors_.clear();
    for (const auto& point : raw_scans[i]) {
      const double range_squared = static_cast<double>(point.x) * point.x +
                                   static_cast<double>(point.y) * point.y +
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
          rangeToColor(std::sqrt(range_squared), range_lower, range_upper));
    }
  };

  // Dense-map mode: same filtering/coloring as raw-scan mode above, but ACCUMULATES
  // (via addScanBatch, so --history applies) instead of replacing each frame - built
  // from raw_scans_ (near-raw, pre-KISS-ICP-downsample points) rather than
  // map_updates_, so density is governed entirely by args->dense_voxel_size_m,
  // independent of KISS-ICP's own (coarser) registration voxel size.
  auto appendDenseScanPoints = [&](std::size_t i) {
    std::vector<Eigen::Vector3d> batch_points;
    std::vector<Eigen::Vector3d> batch_colors;
    for (const auto& point : raw_scans[i]) {
      const double range_squared = static_cast<double>(point.x) * point.x +
                                   static_cast<double>(point.y) * point.y +
                                   static_cast<double>(point.z) * point.z;
      if (range_squared < range_lower_squared || range_squared > range_upper_squared) {
        continue;
      }
      if (point.z < z_lower || point.z > z_upper) {
        continue;
      }
      const auto world_point = slam_stack::odometry::transformPoint(point, trajectory[i]);
      batch_points.push_back(slam_stack::odometry::toEigenVector3d(world_point));
      batch_colors.push_back(rangeToColor(std::sqrt(range_squared), range_lower, range_upper));
    }
    addScanBatch(std::move(batch_points), std::move(batch_colors));
  };

  // Adds one map-mode scan's points, applying the same height and distance-from-ego
  // filters as raw-scan mode (--history applies here too, via addScanBatch). Points
  // here are already in world frame (unlike raw-scan mode's sensor-local points), so
  // "distance from ego" is measured against that scan's own ego position, not a fixed
  // origin.
  auto appendMapPoints = [&](const std::vector<slam_stack::data_types::PointXYZ_I>& points,
                             const Eigen::Vector3d& ego_position) {
    std::vector<Eigen::Vector3d> batch_points;
    std::vector<Eigen::Vector3d> batch_colors;
    for (const auto& point : points) {
      if (point.z < z_lower || point.z > z_upper) {
        continue;
      }
      const auto world_point = slam_stack::odometry::toEigenVector3d(point);
      const double range_squared = (world_point - ego_position).squaredNorm();
      if (range_squared < range_lower_squared || range_squared > range_upper_squared) {
        continue;
      }
      batch_points.push_back(world_point);
      batch_colors.push_back(map_colormap ? rangeToColor(point.z, map_z_lower, map_z_upper)
                                          : kMapColor);
    }
    addScanBatch(std::move(batch_points), std::move(batch_colors));
  };

  // Seed both geometries with the first scan's data before AddGeometry(): adding an
  // empty PointCloud/LineSet triggers Open3D warnings and can leave the LineSet shader
  // permanently unbound, so frame 0 is applied here rather than inside the loop below.
  if (raw_mode) {
    setRawScanFrame(0);
  } else if (dense_mode) {
    appendDenseScanPoints(0);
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

  // Direction of travel at frame i, from estimated pose positions rather than assuming
  // which local sensor axis is "forward" - works regardless of that convention, and the
  // whole trajectory is already known so looking ahead/behind is free. Uses a +-10-frame
  // window (~2s at KITTI's 10Hz), not just consecutive frames: scans are only ~0.1s
  // apart, so a single-step delta is a small vector, and per-scan pose noise (real, even
  // with correct registration) turns into large *angular* swings once that short vector
  // is normalized - that's what was causing the camera to visibly shake. Averaging over
  // a longer baseline keeps real turns but damps that per-frame jitter.
  auto computeForward = [&](std::size_t i) -> Eigen::Vector3d {
    constexpr std::size_t kSmoothingWindow = 20;
    const std::size_t lo = (i > kSmoothingWindow) ? i - kSmoothingWindow : 0;
    const std::size_t hi = std::min(i + kSmoothingWindow, trajectory.size() - 1);
    const Eigen::Vector3d delta = trajectory[hi].translation() - trajectory[lo].translation();
    return delta.norm() < 1e-6 ? Eigen::Vector3d(1.0, 0.0, 0.0) : delta.normalized();
  };

  // For --angle: blends --chase's horizontal "behind" direction with --topdown's
  // straight-up direction, by tilt_deg. 0 degrees reduces to -forward (chase); 90
  // degrees reduces to world-up (topdown) - see the front_ derivation comments below.
  const double tilt_rad = args->tilt_deg * std::numbers::pi / 180.0;
  auto computeAngledFront = [&](std::size_t i) -> Eigen::Vector3d {
    const Eigen::Vector3d world_up(0.0, 0.0, 1.0);
    return (-computeForward(i) * std::cos(tilt_rad) + world_up * std::sin(tilt_rad)).normalized();
  };

  const bool chase_mode = args->chase_mode && !args->topdown_mode;
  const bool angle_mode = args->angle_mode && !args->topdown_mode && !args->chase_mode;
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
  } else if (chase_mode) {
    // front_ points from lookat toward the eye, so -forward places the eye behind the
    // vehicle relative to its direction of travel, looking toward (and beyond) it - a
    // chase-cam view "riding in the car" rather than a fixed in-cabin viewpoint, which
    // Open3D's zoom-driven distance model isn't set up to place at literally zero
    // distance from a point cloud it's also trying to fit in frame.
    auto& view = visualizer.GetViewControl();
    view.SetFront(-computeForward(0));
    view.SetUp(Eigen::Vector3d(0.0, 0.0, 1.0));
    view.SetLookat(trajectory[0].translation());
    view.SetZoom(args->zoom_level);
  } else if (angle_mode) {
    auto& view = visualizer.GetViewControl();
    view.SetFront(computeAngledFront(0));
    view.SetUp(Eigen::Vector3d(0.0, 0.0, 1.0));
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
  const double kDisplayVoxelSize = static_cast<double>(slam_stack::odometry::kBaseVoxelSize *
                                                       slam_stack::odometry::kMapVoxelScale);
  constexpr std::size_t kMaxDisplayPoints = 500'000;
  for (std::size_t i = 1; i < trajectory.size(); ++i) {
    if (raw_mode) {
      setRawScanFrame(i);
    } else if (dense_mode) {
      appendDenseScanPoints(i);
      // The voxel-cap safety valve and --history are two different bounding
      // strategies (density reduction vs. a hard scan-count window) that would
      // fight each other if both ran - addScanBatch's rebuild would just undo this
      // downsample on the next frame - so this only applies when history is off.
      if (history_limit == 0 && map_cloud->points_.size() > kMaxDisplayPoints) {
        auto downsampled = map_cloud->VoxelDownSample(args->dense_voxel_size_m);
        map_cloud->points_ = downsampled->points_;
        map_cloud->colors_ = downsampled->colors_;
      }
    } else {
      appendMapPoints(map_updates[i], trajectory[i].translation());
      if (history_limit == 0 && map_cloud->points_.size() > kMaxDisplayPoints) {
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
    } else if (chase_mode) {
      // Direction of travel changes as the vehicle turns, so the chase camera needs
      // SetFront() updated every frame too, not just SetLookat() - both are cheap.
      auto& view = visualizer.GetViewControl();
      view.SetFront(-computeForward(i));
      view.SetLookat(position);
    } else if (angle_mode) {
      auto& view = visualizer.GetViewControl();
      view.SetFront(computeAngledFront(i));
      view.SetLookat(position);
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

  if (!args->topdown_mode && !chase_mode && !angle_mode) {
    visualizer.ResetViewPoint(true);
  }
  std::cout << "Playback complete. Close the window to exit.\n";
  visualizer.Run();
  visualizer.DestroyVisualizerWindow();
  return EXIT_SUCCESS;
}
