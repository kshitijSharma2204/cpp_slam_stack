/**
 * @file run_odometry.cpp
 * @author Kshitij Sharma
 * @brief Runs the full replay pipeline (load -> preprocess -> deskew -> odometry) over
 * one KITTI raw drive, writes the estimated trajectory, and optionally evaluates it
 * against KITTI ground-truth poses.
 * @version 0.1
 * @date 2026-09-20
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "config/ConfigReader.hpp"
#include "evaluation/TrajectoryEvaluator.hpp"
#include "evaluation/TrajectoryIO.hpp"
#include "kitti/CalibParser.hpp"
#include "kitti/DataLoader.hpp"
#include "loop_closure/LoopDetector.hpp"
#include "mapping/MapExport.hpp"
#include "odometry/Odometry.hpp"
#include "pipeline/PipelineRunner.hpp"
#include "pipeline/PipelineTypes.hpp"
#include "pose_graph/TrajectoryCorrection.hpp"
#include "preprocessor/PreprocessorTypes.hpp"
#include "replay/ReplayClock.hpp"

namespace {

/// @brief Parsed command-line arguments for this binary.
struct CliArgs {
  std::filesystem::path config_path;                            ///< Dataset config JSON.
  std::string sequence_id;                                      ///< Sequence id to look up.
  std::filesystem::path output_trajectory;                      ///< Where to write poses.
  std::optional<std::filesystem::path> ground_truth_path;       ///< Optional GT poses file.
  std::optional<std::filesystem::path> calib_velo_to_cam_path;  ///< Optional calib file.
  std::optional<std::filesystem::path> slam_output;  ///< Loop-closed trajectory, if wanted.
  std::optional<std::filesystem::path> map_output;   ///< Loop-closed map (.ply), if wanted.
  std::size_t start_index{0};  ///< First scan index to process.
  std::size_t end_index{0};    ///< Last scan index, exclusive (0 = whole sequence).
};

/// @brief Prints this binary's flag usage to stderr.
void printUsage(const char* program_name) {
  std::cerr << "Usage: " << program_name
            << " --config <dataset_config.json> --seq <id> --out <trajectory.txt>"
               " [--gt <ground_truth_poses.txt>] [--calib <calib_velo_to_cam.txt>]"
               " [--slam-out <trajectory.txt>] [--map-out <map.ply>]"
               " [--start <index>] [--end <index>]\n"
               "--slam-out and --map-out enable loop closure, run once after the last scan.\n";
}

/// @brief Parses argv into CliArgs; returns nullopt on any unknown flag or missing value.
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
    } else if (flag == "--out") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.output_trajectory = *value;
    } else if (flag == "--gt") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.ground_truth_path = *value;
    } else if (flag == "--calib") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.calib_velo_to_cam_path = *value;
    } else if (flag == "--slam-out") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.slam_output = *value;
    } else if (flag == "--map-out") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.map_output = *value;
    } else if (flag == "--start") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.start_index = std::stoul(*value);
    } else if (flag == "--end") {
      auto value = next_value();
      if (!value) return std::nullopt;
      args.end_index = std::stoul(*value);
    } else {
      return std::nullopt;
    }
  }

  if (args.config_path.empty() || args.sequence_id.empty() || args.output_trajectory.empty()) {
    return std::nullopt;
  }
  return args;
}

/// @brief Loop-closed poses: one per scan, and one per keyframe.
struct SlamResult {
  std::vector<Sophus::SE3d> trajectory;      ///< Corrected pose of every scan.
  std::vector<Sophus::SE3d> keyframe_poses;  ///< Corrected pose of every keyframe.
};

/// @brief Detects loops and optimizes the pose graph; returns nullopt if that fails.
std::optional<SlamResult> closeLoops(const std::vector<Sophus::SE3d>& trajectory,
                                     const std::vector<slam_stack::mapping::Keyframe>& keyframes) {
  // ICP between two visits is less certain than odometry between adjacent keyframes.
  constexpr slam_stack::pose_graph::EdgeNoise kLoopNoise{0.1, 0.005};

  const auto start = std::chrono::steady_clock::now();
  const auto loops = slam_stack::loop_closure::detectLoops(keyframes);
  const auto detected = std::chrono::steady_clock::now();

  auto graph = slam_stack::pose_graph::buildOdometryGraph(keyframes, {});
  for (const auto& loop : loops) {
    if (!graph.addLoopEdge(loop.from, loop.to, loop.from_T_to, kLoopNoise)) {
      return std::nullopt;
    }
  }
  const auto result = graph.optimize();
  const auto optimized = std::chrono::steady_clock::now();
  if (!result.success) {
    return std::nullopt;
  }

  const auto kept = std::count_if(result.loop_weights.begin(), result.loop_weights.end(),
                                  [](double weight) { return weight > 0.5; });
  std::cout << "Loops:           " << loops.size() << " verified, " << kept
            << " kept by the optimizer\n"
            << "Loop detection:  " << std::chrono::duration<double>(detected - start).count()
            << " s\n"
            << "Optimization:    " << std::chrono::duration<double>(optimized - detected).count()
            << " s\n";

  auto corrected =
      slam_stack::pose_graph::correctTrajectory(trajectory, keyframes, graph.poses());
  if (!corrected) {
    return std::nullopt;
  }
  return SlamResult{std::move(*corrected), graph.poses()};
}

/// @brief Prints every trajectory metric against ground truth in the same frame.
void printEvaluation(const std::string& label, const std::vector<Sophus::SE3d>& trajectory,
                     const std::vector<Sophus::SE3d>& ground_truth) {
  const auto error =
      slam_stack::evaluation::evaluateRelativePoseError(trajectory, ground_truth);
  const std::size_t compared = std::min(trajectory.size(), ground_truth.size());
  std::cout << "\n--- " << label << ": evaluation over " << compared << " poses ---\n";
  std::cout << "Mean relative translation error (m): " << error.mean_translation_error << "\n";
  std::cout << "RMSE relative translation error (m): " << error.rmse_translation_error << "\n";
  std::cout << "Mean relative rotation error (deg):   " << error.mean_rotation_error_deg << "\n";

  const auto segments = slam_stack::evaluation::evaluateSegmentError(trajectory, ground_truth);
  if (segments.segment_count > 0) {
    std::cout << "KITTI translation drift (%):          " << segments.translation_percent << "\n";
    std::cout << "KITTI rotation drift (deg/100m):      " << segments.rotation_deg_per_100m << "\n";
  } else {
    std::cout << "KITTI drift: n/a (drive shorter than 100 m)\n";
  }
  std::cout << "Absolute trajectory error, RMSE (m):  "
            << slam_stack::evaluation::evaluateAbsoluteTrajectoryError(trajectory,
                                                                       ground_truth)
            << "\n";
}

}  // namespace

int main(int argc, char** argv) {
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
  slam_stack::replay::ReplayClock clock(100000.0);  // as-fast-as-possible replay for evaluation

  slam_stack::pipeline::PipelineParams pipeline_params{64, args->start_index, args->end_index};
  pipeline_params.record_keyframes = true;
  // We disable the preprocessor's own downsampling here, since Odometry already runs
  // its own KISS-ICP double-downsampling with different, centroid-based semantics.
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

  slam_stack::pipeline::PipelineRunner runner(loader, clock, pipeline_params, preprocessor_params,
                                              odometry_params);
  runner.start();
  runner.join();

  const auto stats = runner.stats();
  std::cout << "Processed scans: " << stats.processed_scans << "\n";
  std::cout << "Load failures:   " << stats.load_failures << "\n";

  std::size_t keyframe_points = 0;
  for (const auto& keyframe : runner.keyframes()) {
    keyframe_points += keyframe.points.size();
  }
  std::cout << "Keyframes:       " << runner.keyframes().size() << " (" << keyframe_points
            << " points)\n";

  const auto& trajectory = runner.trajectory();
  slam_stack::evaluation::writeKittiPoses(trajectory, args->output_trajectory);
  std::cout << "Wrote " << trajectory.size() << " poses to " << args->output_trajectory << "\n";

  std::optional<SlamResult> slam;
  if (args->slam_output || args->map_output) {
    slam = closeLoops(trajectory, runner.keyframes());
    if (!slam) {
      std::cerr << "Loop closure failed; only the odometry trajectory was written.\n";
      return EXIT_FAILURE;
    }
    if (args->slam_output) {
      slam_stack::evaluation::writeKittiPoses(slam->trajectory, *args->slam_output);
      std::cout << "Wrote loop-closed trajectory to " << *args->slam_output << "\n";
    }
    if (args->map_output) {
      if (!slam_stack::mapping::writeMapPly(runner.keyframes(), slam->keyframe_poses,
                                            *args->map_output)) {
        std::cerr << "Failed to write map to " << *args->map_output << "\n";
        return EXIT_FAILURE;
      }
      std::cout << "Wrote loop-closed map to " << *args->map_output << "\n";
    }
  }

  if (!args->ground_truth_path || !args->calib_velo_to_cam_path) {
    return EXIT_SUCCESS;
  }

  const auto ground_truth_cam = slam_stack::evaluation::loadKittiPoses(*args->ground_truth_path);
  const auto tr_velo_to_cam = slam_stack::kitti::parseRigidCalib(*args->calib_velo_to_cam_path);
  if (!ground_truth_cam || !tr_velo_to_cam) {
    std::cerr << "Failed to load ground truth or calibration; skipping evaluation.\n";
    return EXIT_SUCCESS;
  }

  // Ground truth is in the camera frame but our estimate is in the velodyne frame, so
  // we convert each ground-truth pose into the velodyne frame before comparing them.
  std::vector<Sophus::SE3d> ground_truth_velo;
  ground_truth_velo.reserve(ground_truth_cam->size());
  for (const auto& pose_cam : *ground_truth_cam) {
    ground_truth_velo.push_back(pose_cam * (*tr_velo_to_cam));
  }

  printEvaluation("Odometry", trajectory, ground_truth_velo);
  if (slam) {
    printEvaluation("Loop-closed", slam->trajectory, ground_truth_velo);
  }

  return EXIT_SUCCESS;
}
