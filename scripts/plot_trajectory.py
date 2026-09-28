#!/usr/bin/env python3
"""Overlay one or more run_odometry trajectory outputs on a single top-down plot,
optionally against KITTI ground truth.

Each trajectory file is in the KITTI pose format written by run_odometry --out:
one line per pose, 12 space-separated floats (row-major top 3 rows of the 4x4
transform). Only the translation (columns 3, 7, 11) is used here.

Ground-truth pose files use the same 12-float format but are expressed in the
camera frame, while run_odometry's estimates are in the velodyne frame - so
--gt requires --calib (the same calib_velo_to_cam.txt passed to run_odometry)
to convert ground truth into the velodyne frame first. This mirrors exactly
what run_odometry's own evaluation does (src/kitti/CalibParser.cpp,
apps/run_odometry.cpp), so the overlay lines up correctly instead of being
offset/rotated by the camera<->velodyne extrinsic.

Usage:
    python3 scripts/plot_trajectory.py results/seq00_baseline.txt

    python3 scripts/plot_trajectory.py results/seq00_baseline.txt:baseline \
        results/seq00_dense.txt:dense-voxel-0.1 --output results/seq00_compare.png

    python3 scripts/plot_trajectory.py results/trajectory_00.txt \
        --gt /path/to/data_odometry_poses/dataset/poses/00.txt \
        --calib /path/to/calib_velo_to_cam.txt
"""

import argparse
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def load_translations(path: Path) -> np.ndarray:
    values = np.loadtxt(path)
    if values.ndim == 1:
        values = values.reshape(1, -1)
    if values.shape[1] != 12:
        raise ValueError(f"{path}: expected 12 values per line, got {values.shape[1]}")
    return values[:, [3, 7, 11]]  # tx, ty, tz


def load_pose_matrices(path: Path) -> np.ndarray:
    """Load a KITTI pose file as an (N, 4, 4) array of homogeneous transforms."""
    values = np.loadtxt(path)
    if values.ndim == 1:
        values = values.reshape(1, -1)
    if values.shape[1] != 12:
        raise ValueError(f"{path}: expected 12 values per line, got {values.shape[1]}")
    matrices = np.tile(np.eye(4), (values.shape[0], 1, 1))
    matrices[:, :3, :4] = values.reshape(-1, 3, 4)
    return matrices


def load_calib_cam_from_velo(path: Path) -> np.ndarray:
    """Parse calib_velo_to_cam.txt's R:/T: lines into a 4x4 cam<-velo transform
    (X_cam = R @ X_velo + T), matching CalibParser::parseRigidCalib."""
    rotation = None
    translation = None
    with open(path) as calib_file:
        for line in calib_file:
            if line.startswith("R:"):
                rotation = np.array([float(x) for x in line[2:].split()]).reshape(3, 3)
            elif line.startswith("T:"):
                translation = np.array([float(x) for x in line[2:].split()])
    if rotation is None or translation is None:
        raise ValueError(f"{path}: missing R: and/or T: line")
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def load_gt_poses_in_velo_frame(gt_path: Path, calib_path: Path) -> np.ndarray:
    """Convert KITTI ground-truth poses (camera frame) into the velodyne frame:
    world<-velo = world<-cam @ cam<-velo, same composition as run_odometry's own
    evaluation. That composition's "world" is still anchored to the ground-truth
    file's own origin (camera frame 0), so world<-velo[0] comes out as cam<-velo
    (the small extrinsic offset) rather than identity - whereas run_odometry always
    starts its own estimate at identity (Odometry.cpp: final_pose = Sophus::SE3d()).
    Left-multiplying by the inverse of the first pose re-anchors ground truth to
    that same identity-at-frame-0 convention, so it lines up with an estimated
    trajectory instead of being offset/rotated by the camera<->velodyne extrinsic."""
    cam_from_velo = load_calib_cam_from_velo(calib_path)
    world_from_cam = load_pose_matrices(gt_path)
    world_from_velo = world_from_cam @ cam_from_velo
    return np.linalg.inv(world_from_velo[0]) @ world_from_velo


def load_gt_translations_in_velo_frame(gt_path: Path, calib_path: Path) -> np.ndarray:
    """Translation-only convenience wrapper around load_gt_poses_in_velo_frame,
    for callers that just want the top-down path rather than full poses."""
    return load_gt_poses_in_velo_frame(gt_path, calib_path)[:, :3, 3]


def parse_trajectory_arg(arg: str) -> tuple[Path, str]:
    if ":" in arg:
        path_str, label = arg.split(":", 1)
        return Path(path_str), label
    path = Path(arg)
    return path, path.stem


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("trajectories", nargs="+",
                        help="Trajectory file(s), as 'path' or 'path:label'")
    parser.add_argument("--gt", type=Path, default=None,
                        help="KITTI ground-truth pose file (camera frame) to overlay")
    parser.add_argument("--calib", type=Path, default=None,
                        help="calib_velo_to_cam.txt, required alongside --gt")
    parser.add_argument("--gt-label", default="ground truth")
    parser.add_argument("--output", type=Path, default=None,
                        help="Save the plot here instead of showing it interactively")
    parser.add_argument("--title", default="Estimated trajectory (top-down)")
    args = parser.parse_args()

    if args.gt and not args.calib:
        parser.error("--gt requires --calib to convert ground truth into the velodyne "
                     "frame that estimated trajectories are already in")

    fig, ax = plt.subplots(figsize=(8, 8))

    if args.gt:
        gt_translations = load_gt_translations_in_velo_frame(args.gt, args.calib)
        ax.plot(gt_translations[:, 0], gt_translations[:, 1], label=args.gt_label,
               color="black", linestyle="--", linewidth=1.5, zorder=1)

    for arg in args.trajectories:
        path, label = parse_trajectory_arg(arg)
        translations = load_translations(path)
        line, = ax.plot(translations[:, 0], translations[:, 1], label=label, linewidth=1.5)
        color = line.get_color()
        ax.scatter(*translations[0, :2], marker="o", s=40, color=color, zorder=5)
        ax.scatter(*translations[-1, :2], marker="x", s=40, color=color, zorder=5)

    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(args.title)
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, linestyle="--", alpha=0.4)
    ax.legend()
    fig.tight_layout()

    if args.output:
        fig.savefig(args.output, dpi=150)
        print(f"Saved plot to {args.output}")
    else:
        plt.show()

    return 0


if __name__ == "__main__":
    sys.exit(main())
