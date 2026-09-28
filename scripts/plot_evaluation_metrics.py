#!/usr/bin/env python3
"""Plots per-step relative pose error (translation and rotation) for a run_odometry
trajectory against ground truth, mirroring TrajectoryEvaluator::evaluateRelativePoseError
(src/evaluation/TrajectoryEvaluator.cpp) so the plotted mean/RMSE lines match what
run_odometry prints on the command line.

Usage:
    python3 scripts/plot_evaluation_metrics.py results/seq_00/trajectory_00.txt \
        --gt /path/to/data_odometry_poses/dataset/poses/00.txt \
        --calib /path/to/calib_velo_to_cam.txt \
        --output results/seq_00/evaluation_metrics_00.png
"""

import argparse
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from plot_trajectory import load_gt_poses_in_velo_frame, load_pose_matrices


def rotation_angle_deg(rotation: np.ndarray) -> float:
    """Rotation angle of a 3x3 matrix, matching Eigen::AngleAxisd(...).angle()."""
    cos_theta = np.clip((np.trace(rotation) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(cos_theta)))


def compute_relative_pose_errors(estimated: np.ndarray,
                                 ground_truth: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Per-step translation (m) and rotation (deg) error between consecutive poses,
    the same delta_gt.inverse() * delta_est composition TrajectoryEvaluator uses."""
    n = min(len(estimated), len(ground_truth))
    translation_errors = np.zeros(n - 1)
    rotation_errors_deg = np.zeros(n - 1)
    for i in range(1, n):
        delta_est = np.linalg.inv(estimated[i - 1]) @ estimated[i]
        delta_gt = np.linalg.inv(ground_truth[i - 1]) @ ground_truth[i]
        error = np.linalg.inv(delta_gt) @ delta_est
        translation_errors[i - 1] = np.linalg.norm(error[:3, 3])
        rotation_errors_deg[i - 1] = rotation_angle_deg(error[:3, :3])
    return translation_errors, rotation_errors_deg


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("trajectory", type=Path, help="Estimated trajectory from run_odometry --out")
    parser.add_argument("--gt", type=Path, required=True,
                        help="KITTI ground-truth pose file (camera frame)")
    parser.add_argument("--calib", type=Path, required=True, help="calib_velo_to_cam.txt")
    parser.add_argument("--output", type=Path, default=None,
                        help="Save the plot here instead of showing it interactively")
    args = parser.parse_args()

    estimated = load_pose_matrices(args.trajectory)
    ground_truth = load_gt_poses_in_velo_frame(args.gt, args.calib)
    translation_errors, rotation_errors_deg = compute_relative_pose_errors(estimated, ground_truth)

    mean_translation = translation_errors.mean()
    rmse_translation = np.sqrt((translation_errors ** 2).mean())
    mean_rotation = rotation_errors_deg.mean()

    print(f"Evaluated over {len(translation_errors)} steps")
    print(f"Mean relative translation error (m): {mean_translation}")
    print(f"RMSE relative translation error (m): {rmse_translation}")
    print(f"Mean relative rotation error (deg):   {mean_rotation}")

    fig, (ax_translation, ax_rotation) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    steps = np.arange(1, len(translation_errors) + 1)

    ax_translation.plot(steps, translation_errors, linewidth=0.8, color="tab:blue")
    ax_translation.axhline(mean_translation, color="black", linestyle="--", linewidth=1,
                           label=f"mean = {mean_translation:.4f} m")
    ax_translation.axhline(rmse_translation, color="tab:red", linestyle="--", linewidth=1,
                           label=f"RMSE = {rmse_translation:.4f} m")
    ax_translation.set_ylabel("translation error (m)")
    ax_translation.set_title("Per-step relative pose error vs. ground truth")
    ax_translation.legend()
    ax_translation.grid(True, linestyle="--", alpha=0.4)

    ax_rotation.plot(steps, rotation_errors_deg, linewidth=0.8, color="tab:green")
    ax_rotation.axhline(mean_rotation, color="black", linestyle="--", linewidth=1,
                        label=f"mean = {mean_rotation:.4f} deg")
    ax_rotation.set_xlabel("scan index")
    ax_rotation.set_ylabel("rotation error (deg)")
    ax_rotation.legend()
    ax_rotation.grid(True, linestyle="--", alpha=0.4)

    fig.tight_layout()

    if args.output:
        fig.savefig(args.output, dpi=150)
        print(f"Saved plot to {args.output}")
    else:
        plt.show()

    return 0


if __name__ == "__main__":
    sys.exit(main())
