# Project1 - KITTI C++ LiDAR (-IMU) Odometry/SLAM Stack

A production-structured C++ stack that replays a KITTI raw drive through a bounded,
multithreaded pipeline, estimates the vehicle's trajectory with a KISS-ICP-style
scan-to-map LiDAR odometry front end, evaluates it against ground truth, and can
replay the result live in an Open3D viewer.

Goal
----
- deterministic KITTI replay
- a bounded multithreaded pipeline
- LiDAR preprocessing and odometry
- later: IMU fusion / ESKF (optional SLAM) - see [Future Scope](#future-scope)

Constraints
-----------
- No ROS
- No unbounded queues
- Instrumentation is mandatory
- Warnings treated as errors

Environment
-----------
- OS: Ubuntu 24.04
- Compiler: clang++
- C++ Standard: C++20
- Build system: CMake + Ninja

## Quickstart

1. **Build** (Release, for actually running against real data):
   ```bash
   cmake --preset release
   cmake --build --preset release
   ```
2. **Point the config at your local KITTI raw-data copy.** Copy the example and fill
   in the Velodyne/OXTS folders for each sequence you have:
   ```bash
   cp src/config/dataset_config.example.json src/config/dataset_config.json
   ```
   `dataset_config.json` is gitignored - every checkout needs its own copy with
   local paths.
3. **Run odometry headlessly**, writing a trajectory and (with `--gt`/`--calib`)
   evaluation metrics:
   ```bash
   ./build/release/run_odometry --config src/config/dataset_config.json --seq 00 \
     --out results/trajectory_00.txt \
     --gt <path-to-kitti-odometry-poses>/00.txt \
     --calib <path-to-kitti-raw-calib>/calib_velo_to_cam.txt
   ```
4. **Watch it interactively:**
   ```bash
   ./build/release/visualize_odometry --config src/config/dataset_config.json --seq 00 --end 1000
   ```
5. **Plot the trajectory**, optionally against ground truth:
   ```bash
   python3 scripts/plot_trajectory.py results/trajectory_00.txt \
     --gt <path-to-kitti-odometry-poses>/00.txt \
     --calib <path-to-kitti-raw-calib>/calib_velo_to_cam.txt
   ```

Full flag reference for both binaries and the plotting script: see
[Binaries Reference](#binaries-reference) below, or run either binary with `--help`.

## Architecture

```mermaid
flowchart TB
    subgraph Disk["KITTI raw drive"]
        VP["Velodyne point clouds"]
        OX["OXTS pose / velocity frames"]
    end

    subgraph ProducerThread["Producer thread"]
        DL["DataLoader"]
        RC["ReplayClock / ReplayScheduler<br/>paces scans by original capture timestamps"]
    end

    BQ[("Bounded queue<br/>fixed capacity, blocks the producer<br/>when the consumer falls behind")]

    subgraph ConsumerThread["Consumer thread"]
        PP["Preprocessor<br/>reject invalid points -&gt; range filter -&gt; voxel downsample"]
        DS["Deskew<br/>undistort scan using OXTS velocity"]
        OD["Odometry<br/>scan-to-map ICP against a VoxelMap"]
    end

    VP --> DL
    OX --> DL
    DL --> RC --> BQ --> PP --> DS --> OD

    OD --> TRAJ["Trajectory: one SE3 pose per scan"]
    OD --> MAP["Map updates: this scan's inserted points"]

    TRAJ --> IO["TrajectoryIO::writeKittiPoses"]
    IO --> OUT["run_odometry --out trajectory.txt"]
    TRAJ --> EVAL["TrajectoryEvaluator"]
    EVAL --> METRICS["Relative pose error<br/>mean / RMSE translation, mean rotation"]

    TRAJ --> VIZ["visualize_odometry: Open3D window"]
    MAP --> VIZ
```

### Module map

| Path | Responsibility |
|---|---|
| `src/kitti/` | Raw-data types, `DataLoader`, calibration/timestamp/OXTS parsing |
| `src/preprocessor/` | Invalid-point rejection, range filtering, voxel downsampling |
| `src/deskew/` | Motion-distortion correction using OXTS velocity |
| `src/odometry/` | KISS-ICP-style scan-to-map odometry: `VoxelMap`, adaptive threshold, registration |
| `src/pipeline/` | `Producer`/`Consumer` worker threads, bounded queue, `PipelineRunner` orchestration |
| `src/replay/` | `ReplayClock`/`ReplayScheduler` - paces scan delivery by original capture timestamps |
| `src/evaluation/` | `TrajectoryIO` (KITTI pose format) and `TrajectoryEvaluator` (relative pose error) |
| `src/config/` | Dataset path configuration (`dataset_config.json`) |
| `apps/` | `run_odometry` (headless) and `visualize_odometry` (Open3D viewer) |
| `scripts/` | `plot_trajectory.py` and build/CI helper scripts |
| `tests/` | Unit and integration tests (GoogleTest/CTest) |

## Pipeline Walkthrough

What actually happens, step by step, when you run either binary against a KITTI
sequence:

1. **Config lookup.** `ConfigReader` looks up the sequence id you passed (`--seq 00`)
   in `dataset_config.json` and resolves it to that drive's Velodyne and OXTS
   folders.
2. **Two threads start.** `PipelineRunner` spins up a producer thread and a consumer
   thread, connected by a bounded queue (fixed capacity) - if the consumer falls
   behind, the producer blocks instead of piling scans up in memory, per the
   "no unbounded queues" constraint above.
3. **Producer: read and pace.** The producer loads each scan's metadata up front,
   then uses `ReplayClock`/`ReplayScheduler` to release each scan at roughly the
   spacing it was originally captured at, instead of reading the disk as fast as
   possible - a deterministic simulation of a live sensor feed.
4. **Consumer: filter.** For each scan popped off the queue, `Preprocessor` runs
   three filters in order: drop invalid returns, drop points outside the sensor's
   usable range, then voxel-downsample what's left.
5. **Consumer: deskew.** A Velodyne sweep isn't captured instantaneously, so
   `Deskew` re-expresses every point as if the whole scan happened at one instant,
   using the OXTS-reported velocity integrated over each point's actual capture
   offset within the sweep.
6. **Consumer: odometry.** `Odometry::processScan` registers the cleaned, deskewed
   scan against its own running `VoxelMap` (scan-to-map ICP, KISS-ICP style, with
   an adaptive correspondence threshold), inserts the scan's points into that map,
   and records the new estimated pose.
7. **Results accumulate in memory.** Every scan's pose goes into the trajectory;
   every scan's newly-inserted map points go into the map updates. This happens
   for both binaries - `run_odometry` just never reads the map side of it, so the
   map is never written to disk today (see [Future Scope](#future-scope)).
8. **What each binary does with that:**
   - `run_odometry` waits for both threads to finish, writes the whole trajectory
     to `--out` in KITTI pose format, and - if you passed `--gt`/`--calib` -
     evaluates it against ground truth.
   - `visualize_odometry` replays the trajectory and growing map scan-by-scan in
     an Open3D window as the pipeline runs, instead of writing anything to disk.

## Binaries Reference

### `run_odometry` - headless, produces numbers on disk

```
run_odometry --config <dataset_config.json> --seq <id> --out <trajectory.txt>
             [--gt <ground_truth_poses.txt>] [--calib <calib_velo_to_cam.txt>]
             [--start <index>] [--end <index>]
```

- `--config`, `--seq`, `--out` are required; `--start`/`--end` slice which scans to
  process.
- `--gt`/`--calib` are optional and only used together, to evaluate the estimate
  against ground truth (see [Evaluation Methodology](#evaluation-methodology)).
- **Output:** prints processed/failed scan counts, writes the trajectory to
  `--out`, and - if `--gt`/`--calib` were given - prints mean/RMSE relative
  translation error (m) and mean relative rotation error (deg).

### `visualize_odometry` - interactive Open3D window, same pipeline

```
visualize_odometry --config <path> --seq <id> [options]
```

Required: `--config`, `--seq`. Everything else is optional; run with `--help` for
the full built-in reference. Highlights:

- **Render mode** (mutually exclusive, default = accumulated map with a height
  colormap): `--raw-scan` (one scan's raw points, replacing each frame),
  `--dense-map` (raw scans accumulated at a finer voxel size than the
  registration map, `--dense-voxel <m>`), `--map-flat` (flat color instead of
  the colormap), `--history <n|p%>` (keep only the last n scans / p% on screen).
- **Filters** (all modes): `--raw-range-ll/-ul <m>` (distance-from-ego cutoff),
  `--z-ll/-ul <m>` (height cutoff, e.g. `--z-ll -1.4` drops most of the ground
  plane).
- **Camera** (mutually exclusive, precedence `--topdown` > `--angle`):
  `--topdown` (locked overhead), `--angle` (elevated 3/4 view behind the
  vehicle, `--tilt-deg <0-90>`), `--zoom <0.02-2.0>`.
- **Other:** `--start`/`--end`, `--delay-ms`, `--point-size`.
- **Output:** opens a window and plays the map/trajectory back scan-by-scan; no
  file output.

### `scripts/plot_trajectory.py` - overlay trajectories on a top-down plot

```bash
python3 scripts/plot_trajectory.py results/seq00_baseline.txt:baseline \
    results/seq00_dense.txt:dense-voxel-0.1 --output results/seq00_compare.png
```

Each positional argument is `path` or `path:label`, so multiple `run_odometry`
outputs can be overlaid and labeled for comparison. `--gt`/`--calib` overlay
ground truth (converted and re-anchored into the same frame as the estimate -
see below); `--output` saves to a file instead of opening a window.

## Evaluation Methodology

Ground-truth poses (KITTI odometry benchmark) are given in the **camera** frame;
`run_odometry`'s estimate is in the **velodyne** frame. Comparing them requires
converting one into the other with the drive's `calib_velo_to_cam.txt` extrinsic
first - otherwise the comparison (or an overlay plot) is meaningless, offset by
the camera↔velodyne mounting transform:

```mermaid
flowchart TB
    GTCAM["Ground-truth poses, camera frame<br/>world_from_cam_k"]
    CALIB["calib_velo_to_cam.txt<br/>cam_from_velo extrinsic (R, T)"]
    GTVELO["Ground truth, velodyne frame<br/>world_from_velo_k = world_from_cam_k * cam_from_velo"]
    EST["Estimated trajectory<br/>already world_from_velo_k"]
    RPE["Relative Pose Error<br/>per-step delta, frame-offset invariant"]

    GTCAM --> GTVELO
    CALIB --> GTVELO
    GTVELO --> RPE
    EST --> RPE
    RPE --> METRICS["mean / RMSE translation error (m)<br/>mean rotation error (deg)"]
```

`TrajectoryEvaluator` compares via **relative pose error** (the per-step motion
error) rather than absolute position - this cancels out any constant frame
offset between the two trajectories, which is also why `run_odometry`'s
evaluation numbers can look good even though a raw absolute-position overlay
would look offset (see the frame re-anchoring note in
`scripts/plot_trajectory.py`'s `load_gt_translations_in_velo_frame`).

**Frame-count caveat:** KITTI's raw drive folders and the curated odometry-
benchmark ground truth aren't always frame-for-frame identical - the benchmark
subset sometimes trims a few frames off the corresponding raw drive. `run_odometry`
evaluates over `min(estimated_poses, ground_truth_poses)`, silently dropping any
extra frames at the end rather than erroring - check the "Evaluation over N poses"
line if you expect N to exactly match your scan count.

## Known Limitations

This is pure LiDAR odometry - scan-to-map ICP with no loop closure or backend
optimization - so estimation error **accumulates monotonically** over a run,
with no correction mechanism today:

- **Trajectory drift.** Small per-step errors (a few centimeters of translation,
  a fraction of a degree of rotation) compound over long/looping drives.
  Rotation error matters disproportionately: a small heading bias grows into a
  lateral position error proportional to distance traveled.
- **Map inherits the same drift**, since every scan is inserted into the map at
  its *estimated* pose. On a sequence with a loop, this shows up as visible
  ghosting/double walls where the return pass doesn't overlay the first pass of
  the same physical location.
- **No absolute correction.** Nothing here (GPS, map-matching, loop closure)
  bounds the drift - it can only grow with distance, which is a problem for any
  real (ADAS-style) use of this trajectory over more than a short distance.

## Future Scope

Ranked by how directly they address the drift/ghosting above:

1. **Loop closure + pose-graph backend** - detect revisited places (e.g. scan-
   context descriptors) and add a correcting constraint, turning odometry into
   actual SLAM. Directly fixes the ghosting described above.
2. **IMU fusion via ESKF** - already flagged in the project Goal above; smooths
   the per-scan estimate and reduces the rotation error that's the main drift
   driver, but doesn't bound long-term drift by itself.
3. **Absolute correction** (GPS/RTK or map-relative localization) - the piece
   that actually bounds drift to a fixed uncertainty instead of letting it grow
   with distance, which matters if this trajectory is ever consumed by an
   ADAS-style downstream consumer.
4. **Multi-sequence regression benchmark** - script `run_odometry` + evaluation
   across every configured sequence and report per-sequence error, so future
   changes to steps 1–3 can be checked for regressions rather than eyeballed.
5. **Map export** - `run_odometry` accumulates a map internally
   (`Consumer::map_updates_`) but never writes it out; exporting it (e.g. as a
   `.pcd`/`.ply`) would let the accumulated map be inspected or reused without
   `visualize_odometry`.

## Results

_Numbers below are from actual runs; screenshots/plots/video from
`visualize_odometry` are still to be captured and dropped in here._

### Sequence 00

- **Command:**
  ```bash
  ./build/release/run_odometry --config src/config/dataset_config.json --seq 00 \
    --out results/trajectory_00.txt --gt <poses>/00.txt --calib <calib>/calib_velo_to_cam.txt
  ```
- **Processed scans:** 4544 (0 load failures) · **Evaluated over:** 4541 poses
- **Metrics:**

  | Metric | Value |
  |---|---|
  | Mean relative translation error (m) | 0.0318695 |
  | RMSE relative translation error (m) | 0.0406346 |
  | Mean relative rotation error (deg) | 0.110326 |

- **Trajectory plot** (estimated vs. ground truth, top-down):

  ![Sequence 00: estimated trajectory vs. ground truth](results/gt_vs_kiss_icp_00.png)

  Generated with:
  ```bash
  python3 scripts/plot_trajectory.py results/trajectory_00.txt \
    --gt <poses>/00.txt --calib <calib>/calib_velo_to_cam.txt \
    --output results/gt_vs_kiss_icp_00.png
  ```
- **Visualizer screenshots/video:** _TODO - capture from `visualize_odometry`,
  particularly around the loop-closure point where map ghosting is expected_


## Development

### Build & Test (CMake Presets)

#### Debug
```bash
cmake --preset debug
cmake --build --preset debug
ctest --preset debug
```

#### AddressSanitizer (ASan)
Leak detection is disabled in this environment because LeakSanitizer conflicts with sandboxed test discovery.
```bash
cmake --preset asan
cmake --build --preset asan
ASAN_OPTIONS=detect_leaks=0 ctest --preset asan
```

#### UndefinedBehaviorSanitizer (UBSan)
```bash
cmake --preset ubsan
cmake --build --preset ubsan
ctest --preset ubsan
```

#### ThreadSanitizer (TSan)
Available for concurrency debugging; not part of the current M4 validation pass.
```bash
cmake --preset tsan
cmake --build --preset tsan
ctest --preset tsan
```
