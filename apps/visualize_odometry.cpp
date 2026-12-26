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
#include <cmath>
#include <cstdlib>
#include <deque>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <thread>

#include "config/ConfigReader.hpp"
#include "kitti/DataLoader.hpp"
#include "loop_closure/SlamBackEnd.hpp"
#include "mapping/MapMorph.hpp"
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

/// @brief Parsed command-line arguments for this binary.
struct CliArgs {
  std::filesystem::path config_path;  ///< Dataset config JSON.
  std::string sequence_id;            ///< Sequence id to look up.
  std::size_t start_index{0};         ///< First scan index to process.
  std::size_t end_index{0};           ///< Last scan index, exclusive (0 = whole sequence).
  int frame_delay_ms{30};             ///< Delay between rendered frames, in ms.
  bool raw_scan_mode{false};          ///< --raw-scan render mode.
  bool dense_map_mode{false};         ///< --dense-map render mode.
  double dense_voxel_size_m{0.15};    ///< Visualization-only voxel cap for dense-map mode.
  std::optional<std::string> history_arg;   ///< Raw --history value ("n" or "p%"); see main().
  std::optional<double> raw_range_lower_m;  ///< Distance-from-ego lower cutoff, per-mode default.
  std::optional<double> raw_range_upper_m;  ///< Distance-from-ego upper cutoff, per-mode default.
  bool topdown_mode{false};                 ///< Locked overhead camera.
  double zoom_level{0.3};                   ///< Camera distance for topdown/angle modes.
  double z_lower_m{-std::numeric_limits<double>::max()};  ///< Height filter lower cutoff.
  double z_upper_m{std::numeric_limits<double>::max()};   ///< Height filter upper cutoff.
  double point_size{5.0};      ///< Open3D GL point size.
  bool map_flat_color{false};  ///< Opt out of the accumulated-map height colormap.
  bool angle_mode{false};      ///< Elevated 3/4 camera view.
  double tilt_deg{35.0};       ///< --angle's elevation angle, in degrees.
  bool loop_closure{false};    ///< End playback by moving the map to its loop-closed position.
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
      << "Camera (mutually exclusive; precedence --topdown > --angle):\n"
      << "  --topdown           Lock the camera directly above the vehicle, looking down\n"
      << "  --angle             Elevated 3/4 view: behind and above the vehicle, tilted\n"
      << "                      down toward it, facing the direction of travel\n"
      << "                      (computed from consecutive estimated poses)\n"
      << "  --tilt-deg <0-90>   --angle's elevation angle; 0 is eye-level behind the\n"
      << "                      vehicle, 90 is straight down like --topdown (default: 35)\n"
      << "  --zoom <0.02-2.0>   Camera distance for any mode above; smaller = closer\n"
      << "                      (default: 0.3)\n\n"
      << "Loop closure (accumulated-map mode only, without --history):\n"
      << "  --loop-closure      Run loop closure before the window opens, play odometry as\n"
      << "                      usual, then glide the map to its corrected position, close\n"
      << "                      up where odometry was worst, and show the whole map\n\n"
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

/// @brief Google's "turbo" colormap polynomial approximation (public domain), chosen
/// over jet for being perceptually uniform rather than red-heavy at the high end.
Eigen::Vector3d turboColormap(double t) {
  t = std::clamp(t, 0.0, 1.0);
  const double t2 = t * t;
  const double t3 = t2 * t;
  const double t4 = t3 * t;
  const double t5 = t4 * t;

  const double r = 0.13572138 + 4.61539260 * t - 42.66032258 * t2 + 132.13108234 * t3 -
                  152.94239396 * t4 + 59.28637943 * t5;
  const double g = 0.09140261 + 2.19418839 * t + 4.84296658 * t2 - 14.18503333 * t3 +
                  4.27729857 * t4 + 2.82956604 * t5;
  const double b = 0.10667330 + 12.64194608 * t - 60.58204836 * t2 + 110.36276771 * t3 -
                  89.90310912 * t4 + 27.34824973 * t5;

  return {std::clamp(r, 0.0, 1.0), std::clamp(g, 0.0, 1.0), std::clamp(b, 0.0, 1.0)};
}

/// @brief Color by continuous distance-from-ego, normalized against
/// [range_lower, range_upper]. `range` is assumed already within that interval.
Eigen::Vector3d rangeToColor(double range, double range_lower, double range_upper) {
  const double t =
      range_upper > range_lower ? (range - range_lower) / (range_upper - range_lower) : 0.0;
  return turboColormap(t);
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
    } else if (flag == "--angle") {
      args.angle_mode = true;
    } else if (flag == "--loop-closure") {
      args.loop_closure = true;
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
  if (args.loop_closure && (args.raw_scan_mode || args.dense_map_mode || args.history_arg)) {
    std::cerr << "--loop-closure cannot be combined with --raw-scan, --dense-map or --history\n";
    return std::nullopt;
  }
  return args;
}

/// @brief Everything the loop-closure ending animates, prepared before the window opens.
struct LoopClosureEnding {
  slam_stack::mapping::MapMorph map;                ///< Map points before and after.
  std::vector<Eigen::Vector3d> corrected_path;      ///< Loop-closed trajectory positions.
  std::optional<Eigen::Vector3d> focus;  ///< Revisit with the worst misalignment, if any.
};

/// @brief Runs loop closure and prepares the ending; nullopt if loop closure fails.
std::optional<LoopClosureEnding> prepareLoopClosureEnding(
    const slam_stack::pipeline::PipelineRunner& runner, const CliArgs& args) {
  // The ending is drawn at a steady rate, so its size is capped regardless of drive length.
  constexpr std::size_t kMaxMorphPoints = 1'000'000;

  std::cout << "Closing loops (this can take a few minutes on a full drive)...\n";
  const auto& trajectory = runner.trajectory();
  const auto slam = slam_stack::loop_closure::closeLoops(trajectory, runner.keyframes());
  if (!slam) {
    return std::nullopt;
  }
  std::cout << "Loops: " << slam->loops.size() << " of " << slam->loops_verified << " kept, in "
            << slam->detection_seconds << " s\n";

  // Same visibility rules as playback, so no points appear or vanish at the transition.
  const double range_lower = args.raw_range_lower_m.value_or(0.0);
  const double range_upper =
      args.raw_range_upper_m.value_or(std::numeric_limits<double>::max());
  const auto is_visible = [&](const slam_stack::data_types::PointXYZ_I& point, std::size_t scan) {
    const double range =
        (slam_stack::odometry::toEigenVector3d(point) - trajectory[scan].translation()).norm();
    return point.z >= args.z_lower_m && point.z <= args.z_upper_m && range >= range_lower &&
           range <= range_upper;
  };

  LoopClosureEnding ending;
  ending.map = slam_stack::mapping::buildMapMorph(
      runner.mapUpdates(), trajectory, slam->trajectory,
      slam_stack::odometry::kBaseVoxelSize * slam_stack::odometry::kMapVoxelScale,
      kMaxMorphPoints, is_visible);
  for (const auto& pose : slam->trajectory) {
    ending.corrected_path.push_back(pose.translation());
  }

  // How far apart odometry drew two visits to one place is how doubled its walls look.
  double worst_misalignment = 0.0;
  for (const auto& loop : slam->loops) {
    const auto& from = runner.keyframes()[loop.from].pose;
    const auto& to = runner.keyframes()[loop.to].pose;
    const double misalignment =
        (from.inverse() * to).translation().norm() - loop.from_T_to.translation().norm();
    if (misalignment > worst_misalignment) {
      worst_misalignment = misalignment;
      ending.focus = 0.5 * (from.translation() + to.translation());
    }
  }
  return ending;
}

/// @brief Flies to the worst revisit, glides the map and trajectory to their loop-closed
/// positions there, then pulls back to show everything. Timed by the clock, so slow frames
/// never stretch it.
/// @return False if the window was closed.
bool playLoopClosureEnding(open3d::visualization::Visualizer& visualizer,
                           const std::shared_ptr<open3d::geometry::PointCloud>& map_cloud,
                           const std::shared_ptr<open3d::geometry::LineSet>& path,
                           const LoopClosureEnding& ending,
                           const std::vector<Eigen::Vector3d>& corrected_colors, bool angle_mode) {
  constexpr double kCameraMoveSeconds = 3.0;
  constexpr double kHoldSeconds = 1.5;
  constexpr double kGlideSeconds = 4.0;
  constexpr double kElevationRad = 65.0 * std::numbers::pi / 180.0;
  constexpr double kCloseUpExtent = 60.0;  // Meters from the view center to its edge.
  constexpr double kOverviewMargin = 0.65;  // Over half: perspective enlarges the near side.

  auto& view = visualizer.GetViewControl();
  // Open3D zoom is relative to its own bounding box, so convert from meters.
  const double zoom_per_meter = 1.0 / view.GetBoundingBox().GetMaxExtent();

  const auto animate = [&](double seconds, const std::function<void(double)>& draw) {
    const auto start = std::chrono::steady_clock::now();
    double progress = 0.0;
    while (progress < 1.0) {
      const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
      progress = std::min(elapsed.count() / seconds, 1.0);
      draw(slam_stack::mapping::smoothStep(progress));
      if (!visualizer.PollEvents()) {
        return false;
      }
      visualizer.UpdateRender();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
  };
  const auto hold = [&]() { return animate(kHoldSeconds, [](double) {}); };

  // --angle looks along the road, which hides sideways misalignment, so raise the camera.
  const auto move_camera = [&](const Eigen::Vector3d& lookat, double extent_m) {
    open3d::visualization::ViewParameters from;
    view.ConvertToViewParameters(from);
    Eigen::Vector3d front = from.front_;
    if (angle_mode) {
      const Eigen::Vector3d heading(from.front_.x(), from.front_.y(), 0.0);
      front = heading.normalized() * std::cos(kElevationRad) +
              Eigen::Vector3d::UnitZ() * std::sin(kElevationRad);
    }
    const double zoom = extent_m * zoom_per_meter;
    return animate(kCameraMoveSeconds, [&](double s) {
      view.SetFront((1.0 - s) * from.front_ + s * front);
      view.SetLookat((1.0 - s) * from.lookat_ + s * lookat);
      // Zoom is a scale, so blending its logarithm keeps the apparent speed constant.
      view.SetZoom(from.zoom_ * std::pow(zoom / from.zoom_, s));
    });
  };

  if (ending.focus && (!move_camera(*ending.focus, kCloseUpExtent) || !hold())) {
    return false;
  }

  const std::vector<Eigen::Vector3d> original_path = path->points_;
  const std::vector<Eigen::Vector3d> original_colors = map_cloud->colors_;
  const bool glided = animate(kGlideSeconds, [&](double s) {
    slam_stack::mapping::interpolate(ending.map.start, ending.map.end, s, map_cloud->points_);
    slam_stack::mapping::interpolate(original_colors, corrected_colors, s, map_cloud->colors_);
    slam_stack::mapping::interpolate(original_path, ending.corrected_path, s, path->points_);
    visualizer.UpdateGeometry(map_cloud);
    visualizer.UpdateGeometry(path);
  });
  if (!glided || !hold()) {
    return false;
  }

  const auto bounds = map_cloud->GetAxisAlignedBoundingBox();
  return move_camera(bounds.GetCenter(), kOverviewMargin * bounds.GetMaxExtent());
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

  slam_stack::pipeline::PipelineParams pipeline_params{64, args->start_index, args->end_index};
  // Playback needs per-scan points kept in memory, but only the kind this mode renders.
  pipeline_params.record_raw_scans = args->raw_scan_mode || args->dense_map_mode;
  pipeline_params.record_map_updates = !pipeline_params.record_raw_scans;
  pipeline_params.record_keyframes = args->loop_closure;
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
  std::cout << "Processed " << trajectory.size() << " scans.\n";

  if (trajectory.empty()) {
    std::cerr << "No scans processed - nothing to visualize.\n";
    return EXIT_FAILURE;
  }

  std::optional<LoopClosureEnding> ending;
  if (args->loop_closure) {
    ending = prepareLoopClosureEnding(runner, *args);
    if (!ending) {
      std::cerr << "Loop closure failed.\n";
      return EXIT_FAILURE;
    }
  }
  std::cout << "Opening viewer...\n";

  // We resolve --history here: a trailing '%' means a percentage of the total, and
  // otherwise it's an absolute count. Either way we clamp it to the real scan count.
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
  // We use white here instead of a hue from turboColormap()'s own range, so the
  // trajectory line never blends into map points that happen to sit at a similar height.
  const Eigen::Vector3d kTrajectoryColor{1.0, 1.0, 1.0};
  const double range_lower = args->raw_range_lower_m.value_or(raw_mode ? 20.0 : 0.0);
  const double range_upper =
      args->raw_range_upper_m.value_or(raw_mode ? 50.0 : std::numeric_limits<double>::max());
  const double range_lower_squared = range_lower * range_lower;
  const double range_upper_squared = range_upper * range_upper;
  const double z_lower = args->z_lower_m;
  const double z_upper = args->z_upper_m;

  // We compute the height colormap's bounds once upfront, from the 2nd and 98th
  // percentile of every map_updates_ Z value, so the scale stays consistent throughout.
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

  // These hold one batch of points per scan for the --history sliding window, and we
  // drop the oldest batch once the window is full, as a hard cutoff by scan count.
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

  // This adds one scan's points straight onto map_cloud when history_limit is 0, or
  // routes them through the sliding window above otherwise.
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

  // This replaces map_cloud each frame with just that scan's raw points, which is
  // what reveals the Velodyne's per-ring pattern that the accumulated map discards.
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

  // This applies the same filtering as raw-scan mode, but accumulates the points
  // through addScanBatch instead of replacing them, so --history applies here too.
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

  // These points are already in world frame, so we measure distance-from-ego against
  // that scan's own ego position instead of a fixed origin.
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

  // With --loop-closure the thinned map already exists, so we only reveal each scan's share.
  // Playback then costs the same per frame at any map size, and ends on the glide's points.
  auto appendPreparedPoints = [&](std::size_t i) {
    const auto& prepared = ending->map;
    for (std::size_t p = map_cloud->points_.size(); p < prepared.scan_end[i]; ++p) {
      map_cloud->points_.push_back(prepared.start[p]);
      map_cloud->colors_.push_back(
          map_colormap ? rangeToColor(prepared.start[p].z(), map_z_lower, map_z_upper)
                       : kMapColor);
    }
  };

  // We seed both geometries with data before calling AddGeometry(), because adding an
  // empty PointCloud or LineSet can leave the LineSet shader permanently unbound.
  if (raw_mode) {
    setRawScanFrame(0);
  } else if (dense_mode) {
    appendDenseScanPoints(0);
  } else if (ending) {
    appendPreparedPoints(0);
  } else {
    appendMapPoints(map_updates[0], trajectory[0].translation());
  }
  trajectory_line->points_.push_back(trajectory[0].translation());

  // A height or range filter can leave frame 0 with no surviving points, so we defer
  // calling AddGeometry() for the map until it actually has something to show.
  bool map_added = false;
  if (!map_cloud->points_.empty()) {
    visualizer.AddGeometry(map_cloud);
    map_added = true;
  }
  visualizer.AddGeometry(trajectory_line);
  visualizer.ResetViewPoint(true);

  // This estimates the direction of travel at frame i by averaging over a +-20-frame
  // window instead of consecutive frames, which damps per-frame pose-noise jitter.
  auto computeForward = [&](std::size_t i) -> Eigen::Vector3d {
    constexpr std::size_t kSmoothingWindow = 20;
    const std::size_t lo = (i > kSmoothingWindow) ? i - kSmoothingWindow : 0;
    const std::size_t hi = std::min(i + kSmoothingWindow, trajectory.size() - 1);
    const Eigen::Vector3d delta = trajectory[hi].translation() - trajectory[lo].translation();
    return delta.norm() < 1e-6 ? Eigen::Vector3d(1.0, 0.0, 0.0) : delta.normalized();
  };

  // For --angle, we blend a horizontal "behind" direction with --topdown's straight-up
  // direction by tilt_deg, so 0 degrees is eye-level and 90 degrees is straight down.
  const double tilt_rad = args->tilt_deg * std::numbers::pi / 180.0;
  auto computeAngledFront = [&](std::size_t i) -> Eigen::Vector3d {
    const Eigen::Vector3d world_up(0.0, 0.0, 1.0);
    return (-computeForward(i) * std::cos(tilt_rad) + world_up * std::sin(tilt_rad)).normalized();
  };

  const bool angle_mode = args->angle_mode && !args->topdown_mode;
  if (args->topdown_mode) {
    // Open3D's front_ points from the lookat point toward the camera eye, so setting
    // it to (0,0,1) places the camera directly above, looking straight down.
    auto& view = visualizer.GetViewControl();
    view.SetFront(Eigen::Vector3d(0.0, 0.0, 1.0));
    view.SetUp(Eigen::Vector3d(1.0, 0.0, 0.0));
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
  // UpdateGeometry() re-uploads the whole point cloud to the GPU each time, so we only
  // throttle the map cloud with this; the trajectory line stays tiny and cheap to update.
  constexpr std::size_t kMapUpdateEveryNFrames = 5;
  // Consecutive scans overlap heavily before VoxelMap's own cap filters them, so we
  // periodically voxel-downsample the displayed cloud to keep it from growing too dense.
  const double kDisplayVoxelSize = static_cast<double>(slam_stack::odometry::kBaseVoxelSize *
                                                       slam_stack::odometry::kMapVoxelScale);
  constexpr std::size_t kMaxDisplayPoints = 500'000;
  bool window_open = true;
  for (std::size_t i = 1; i < trajectory.size(); ++i) {
    if (raw_mode) {
      setRawScanFrame(i);
    } else if (dense_mode) {
      appendDenseScanPoints(i);
      // We only downsample here when history is off, since addScanBatch's rebuild
      // would otherwise just undo it again on the very next frame.
      if (history_limit == 0 && map_cloud->points_.size() > kMaxDisplayPoints) {
        auto downsampled = map_cloud->VoxelDownSample(args->dense_voxel_size_m);
        map_cloud->points_ = downsampled->points_;
        map_cloud->colors_ = downsampled->colors_;
      }
    } else if (ending) {
      appendPreparedPoints(i);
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
      // We track the ego position every frame with the cheap SetLookat() instead of
      // ResetViewPoint(), which would also reset the locked top-down zoom.
      visualizer.GetViewControl().SetLookat(position);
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
      window_open = false;
      break;
    }
    visualizer.UpdateRender();
    std::this_thread::sleep_for(std::chrono::milliseconds(args->frame_delay_ms));
  }

  if (ending && window_open && map_added) {
    // Recolor by corrected height, so two layers of one street end up the same color.
    std::vector<Eigen::Vector3d> corrected_colors;
    corrected_colors.reserve(ending->map.end.size());
    for (const auto& point : ending->map.end) {
      corrected_colors.push_back(
          map_colormap ? rangeToColor(point.z(), map_z_lower, map_z_upper) : kMapColor);
    }
    playLoopClosureEnding(visualizer, map_cloud, trajectory_line, *ending, corrected_colors,
                          angle_mode);
  } else if (!args->topdown_mode && !angle_mode) {
    visualizer.ResetViewPoint(true);
  }
  std::cout << "Playback complete. Close the window to exit.\n";
  visualizer.Run();
  visualizer.DestroyVisualizerWindow();
  return EXIT_SUCCESS;
}
