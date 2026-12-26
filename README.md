# Project - KITTI C++ LiDAR SLAM Stack

This project replays a KITTI raw drive through a bounded, multithreaded pipeline, and
estimates the vehicle's trajectory along the way using a KISS-ICP-style scan-to-map
LiDAR odometry front end. An optional back end closes loops and corrects the trajectory
and map. It can then evaluate that estimate against ground truth,
and play the finished run back in an Open3D viewer.

[![Sequence 00: loop closure pulling a doubled street back into one](results/seq_00/loop_closure_00.gif)](https://youtu.be/9lAJTbg0weo)

_KITTI sequence 00. Odometry drift drew this street twice; loop closure merges the two copies,
then the camera pulls back to the whole corrected map._

**Full videos (60 s each):** [Sequence 00](https://youtu.be/9lAJTbg0weo) · [Sequence 05](https://youtu.be/_e91abNOK60)

| Absolute trajectory error (RMSE) | Odometry | Loop-closed |
|---|---|---|
| Sequence 00 | 5.19 m | **1.36 m** |
| Sequence 05 | 2.74 m | **0.79 m** |

Full numbers and plots are in [Results](#results).

Goal
----
- deterministic KITTI replay
- a bounded multithreaded pipeline
- LiDAR preprocessing and odometry
- loop closure and pose-graph optimization, run once after the drive
- later: IMU fusion / ESKF - see [Future Scope](#future-scope)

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
   `dataset_config.json` is gitignored, so every checkout needs its own copy filled
   in with local paths.
3. **Run odometry headlessly**, writing a trajectory and (with `--gt`/`--calib`)
   evaluation metrics:
   ```bash
   ./build/release/run_odometry --config src/config/dataset_config.json --seq 00 \
     --out results/seq_00/trajectory_00.txt \
     --gt <path-to-kitti-odometry-poses>/00.txt \
     --calib <path-to-kitti-raw-calib>/calib_velo_to_cam.txt
   ```
4. **Watch it interactively:**
   ```bash
   ./build/release/visualize_odometry --config src/config/dataset_config.json --seq 00 --end 1000
   ```
   To see loop closure correct the map, run the whole drive (the back end takes about two
   minutes on sequence 00 before the window opens):
   ```bash
   ./build/release/visualize_odometry --config src/config/dataset_config.json --seq 00 \
     --angle --point-size 3 --loop-closure
   ```
5. **Plot the trajectory**, optionally against ground truth:
   ```bash
   python3 scripts/plot_trajectory.py results/seq_00/trajectory_00.txt \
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
        DS["Deskew (optional, off by default)<br/>undistort scan using OXTS velocity"]
        OD["Odometry<br/>scan-to-map ICP against a VoxelMap"]
    end

    VP --> DL
    OX --> DL
    DL --> RC --> BQ --> PP --> DS --> OD

    OD --> TRAJ["Trajectory: one SE3 pose per scan"]
    OD --> MAP["Map updates: this scan's inserted points"]
    OD --> KF["KeyframeStore<br/>sparse poses and thinned scans"]

    subgraph BackEnd["SLAM back end (optional, once after the last scan)"]
        LD["LoopDetector<br/>Scan Context match, then ICP check"]
        PG["PoseGraph<br/>robust SE3 optimization"]
        TC["TrajectoryCorrection<br/>applies the result to every scan"]
        LD --> PG --> TC
    end

    KF --> LD
    TRAJ --> TC
    TC --> SLAM["Loop-closed trajectory"]

    TRAJ --> IO["TrajectoryIO::writeKittiPoses"]
    IO --> OUT["run_odometry --out trajectory.txt"]
    TRAJ --> EVAL["TrajectoryEvaluator"]
    SLAM --> EVAL
    EVAL --> METRICS["Relative pose error, KITTI drift,<br/>absolute trajectory error"]
    SLAM --> SLAMOUT["run_odometry --slam-out / --map-out"]

    TRAJ --> VIZ["visualize_odometry: Open3D window"]
    MAP --> VIZ
    SLAM -->|"--loop-closure"| VIZ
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
| `src/mapping/` | `KeyframeStore`: sparse poses and thinned scans for the SLAM back end; `MapExport`: PLY output; `MapMorph`: map points before and after loop closure, for the viewer |
| `src/loop_closure/` | `ScanContext` place descriptor; `LoopDetector`: finds revisits and verifies them with ICP; `SlamBackEnd`: runs the whole back end for both binaries |
| `src/pose_graph/` | `PoseGraph`: robust SE(3) optimizer; `TrajectoryCorrection`: applies its result to every scan |
| `src/evaluation/` | `TrajectoryIO` (KITTI pose format) and `TrajectoryEvaluator` (relative pose error, KITTI drift, absolute trajectory error) |
| `src/config/` | Dataset path configuration (`dataset_config.json`) |
| `apps/` | `run_odometry` (headless) and `visualize_odometry` (Open3D viewer) |
| `scripts/` | `plot_trajectory.py`, `plot_evaluation_metrics.py`, and build/CI helper scripts |
| `tests/` | Unit and integration tests (GoogleTest/CTest) |

## Pipeline Walkthrough

What actually happens, step by step, when you run either binary against a KITTI
sequence:

1. **Config lookup.** `ConfigReader` looks up the sequence id you passed (`--seq 00`)
   in `dataset_config.json` and resolves it to that drive's Velodyne and OXTS
   folders. The optional `vertical_angle_offset_deg` key raises every point by that
   angle on load; 0.205 compensates the known HDL-64E bias in KITTI, as KISS-ICP does.
2. **Two threads start.** `PipelineRunner` spins up a producer thread and a consumer
   thread, connected by a bounded queue with a fixed capacity. If the consumer ever
   falls behind, the producer just blocks instead of piling scans up in memory,
   which is what the "no unbounded queues" constraint above is about.
3. **Producer: read and pace.** The producer loads each scan's metadata up front,
   then uses `ReplayClock`/`ReplayScheduler` to release each scan at roughly the
   spacing it was originally captured at, rather than reading the disk as fast as
   it possibly can. That's what makes this a deterministic simulation of a live
   sensor feed rather than just a fast batch read.
4. **Consumer: filter.** For each scan popped off the queue, `Preprocessor` runs
   three filters in order: drop invalid returns, drop points outside the sensor's
   usable range, then voxel-downsample what's left.
5. **Consumer: deskew (off by default).** `Deskew` can re-express every point as if
   the whole scan happened at one instant, using the OXTS-reported velocity. It derives
   each point's capture time from its index, but KITTI stores points ring by ring, and
   `_sync` drives are understood to be motion-compensated already. Enabling it on these
   drives measurably increases drift, so it stays behind `PipelineParams::enable_deskew`.
6. **Consumer: odometry.** `Odometry::processScan` registers the cleaned, deskewed
   scan against its own running `VoxelMap` (scan-to-map ICP, KISS-ICP style, with
   an adaptive correspondence threshold), inserts the scan's points into that map,
   and records the new estimated pose.
7. **Results accumulate in memory.** Every scan's pose goes into the trajectory.
   Per-scan points are kept only when asked for (`PipelineParams::record_map_updates` /
   `record_raw_scans`), since they grow without bound over a drive: `visualize_odometry`
   records the kind its render mode needs, and `run_odometry` records neither.
8. **Back end: close loops (optional).** With `--slam-out`/`--map-out` or the viewer's
   `--loop-closure`, `closeLoops` runs once after the last scan. `LoopDetector` proposes
   revisits from Scan Context descriptors and keeps those ICP confirms, `PoseGraph`
   optimizes the keyframe poses while down-weighting loops that disagree with the rest, and
   `TrajectoryCorrection` spreads the result over every scan.
9. **What each binary does with that:**
   - `run_odometry` waits for both threads to finish, writes the whole trajectory
     out to `--out` in KITTI pose format, and, if you passed `--gt`/`--calib`,
     evaluates it against ground truth too.
   - `visualize_odometry` also waits for the pipeline to finish, then replays the
     trajectory and growing map scan-by-scan in an Open3D window. Doing the heavy work
     first is what keeps playback smooth. It writes nothing to disk.

## Binaries Reference

### `run_odometry` - headless, produces numbers on disk

```
run_odometry --config <dataset_config.json> --seq <id> --out <trajectory.txt>
             [--gt <ground_truth_poses.txt>] [--calib <calib_velo_to_cam.txt>]
             [--slam-out <trajectory.txt>] [--map-out <map.ply>]
             [--start <index>] [--end <index>]
```

- `--config`, `--seq`, `--out` are required; `--start`/`--end` slice which scans to
  process.
- `--gt`/`--calib` are optional and only used together, to evaluate the estimate
  against ground truth (see [Evaluation Methodology](#evaluation-methodology)).
- `--slam-out`/`--map-out` run loop closure once after the last scan, then write the
  corrected trajectory and/or keyframe map. `--out` always holds plain odometry, and with
  ground truth both are evaluated.
- **Output:** it prints processed/failed scan counts, writes the trajectory to
  `--out`, and, if you gave it `--gt`/`--calib`, also prints the mean/RMSE relative
  translation error (m), mean relative rotation error (deg), KITTI segment drift
  (% and deg/100 m), and absolute trajectory error (m).

### `visualize_odometry` - interactive Open3D window, same pipeline

```
visualize_odometry --config <path> --seq <id> [options]
```

The only flags you actually need are `--config` and `--seq`; everything else below
is optional, and running with `--help` prints the full built-in reference. Here are
the highlights:

- **Render mode** (mutually exclusive, default = accumulated map with a height
  colormap): `--raw-scan` (one scan's raw points, replacing each frame),
  `--dense-map` (raw scans accumulated at a finer voxel size than the
  registration map, `--dense-voxel <m>`), `--map-flat` (flat color instead of
  the colormap), `--history <n|p%>` (keep only the last n scans / p% on screen).
- **Filters** (all modes): `--raw-range-ll/-ul <m>` (distance-from-ego cutoff),
  `--z-ll/-ul <m>` (height cutoff in the default map mode's world frame, or relative
  to the sensor with `--raw-scan`/`--dense-map`). `--z-ll -1.4` drops most of the ground
  there, but in the default mode it also hides every street lower than the start.
- **Camera** (mutually exclusive, precedence `--topdown` > `--angle`):
  `--topdown` (locked overhead), `--angle` (elevated 3/4 view behind the
  vehicle, `--tilt-deg <0-90>`), `--zoom <0.02-2.0>`.
- **Loop closure:** `--loop-closure` runs the back end before the window opens, plays
  odometry as usual, then flies to the worst-aligned revisit, glides the map onto its
  corrected position and pulls back to the whole map. Default map mode only, without
  `--history`. For a recording: `--angle --point-size 3 --loop-closure`.
- **Other:** `--start`/`--end`, `--delay-ms`, `--point-size`.
- **Output:** opens a window and plays the map/trajectory back scan-by-scan; no
  file output.

### `scripts/plot_trajectory.py` - overlay trajectories on a top-down plot

```bash
python3 scripts/plot_trajectory.py results/seq_00/seq00_baseline.txt:baseline \
    results/seq_00/seq00_dense.txt:dense-voxel-0.1 --output results/seq_00/seq00_compare.png
```

Each positional argument is either a plain `path` or a `path:label` pair, so you can
overlay several `run_odometry` outputs at once and label each one for comparison.
Pass `--gt`/`--calib` if you also want ground truth drawn on the same plot (we convert
and re-anchor it into the same frame as the estimate first, as explained below), and
`--output` if you'd rather save the plot to a file than have a window pop up.

### `scripts/plot_evaluation_metrics.py` - per-step translation/rotation error plot

```bash
python3 scripts/plot_evaluation_metrics.py results/seq_00/trajectory_00.txt \
  --gt <poses>/00.txt --calib <calib>/calib_velo_to_cam.txt \
  --output results/seq_00/evaluation_metrics_00.png
```

Unlike `plot_trajectory.py`, `--gt` and `--calib` are both required here, since the
whole point of this script is the comparison. It recomputes the same per-step relative
pose error `TrajectoryEvaluator` does (see [Evaluation Methodology](#evaluation-methodology)
below), then plots translation and rotation error against scan index, with the
mean/RMSE values from that computation drawn on as reference lines. It also prints
those same aggregate numbers to the terminal, so you can check them against what
`run_odometry` printed for the same run.

## Evaluation Methodology

Ground-truth poses from the KITTI odometry benchmark are given in the **camera**
frame, but `run_odometry`'s own estimate comes out in the **velodyne** frame. So
before we can compare the two, we first have to convert one into the other using
the drive's `calib_velo_to_cam.txt` extrinsic. Skip that step and the comparison
(or an overlay plot) is meaningless, since it's offset by the camera-to-velodyne
mounting transform:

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

`TrajectoryEvaluator` compares the two trajectories using **relative pose error**,
which is the per-step motion error rather than absolute position. That choice
cancels out any constant frame offset between them, which is also why
`run_odometry`'s evaluation numbers can still look good even when a raw
absolute-position overlay would look offset (see the frame re-anchoring note in
`scripts/plot_trajectory.py`'s `load_gt_translations_in_velo_frame` if you want the
details).

Per-step error hides accumulated drift, so two more metrics are reported. **KITTI
segment drift** is the relative error over 100-800 m segments divided by their length,
sampled as in the KITTI devkit. **Absolute trajectory error (ATE)** is the position RMSE
after the best rigid alignment to ground truth; loop closure should mainly improve this one.

**Frame-count caveat:** KITTI's raw drive folders and its curated odometry-benchmark
ground truth aren't always frame-for-frame identical, since the benchmark sometimes
trims a few frames off the end of the corresponding raw drive. `run_odometry` just
evaluates over `min(estimated_poses, ground_truth_poses)` and quietly drops whatever
extra frames are left over, rather than erroring out, so check the "Evaluation over
N poses" line if you're expecting N to exactly match your scan count.

## Known Limitations

- **Drift between loops.** Loop closure only corrects drift where the vehicle returns to
  a place it has seen. A drive that never revisits anything gets no correction, and its
  error keeps growing with distance.
- **Offline back end.** Loops are detected and optimized once, after the last scan, so the
  live pose from odometry is never corrected mid-drive. `visualize_odometry` therefore
  shows odometry, ghosting included, until the `--loop-closure` ending.
- **No absolute correction.** Nothing ties the result to GPS or a prior map.
- **Loop thresholds** in `LoopDetectorParams` were checked on sequence 05 and then tested
  unchanged on 00. Other environments or sensors may need different values.

## Future Scope

1. **Live loop closure** - run the back end on its own thread during the drive. Loop
   detection is the slow part (ICP on every candidate), so it needs to get cheaper first.
2. **IMU fusion via ESKF** - reduces the per-scan rotation error that drives drift between
   loops. KITTI `_sync` drives only carry ~10 Hz IMU data; the unsynced ones have 100 Hz.
3. **Absolute correction** (GPS/RTK or map-relative localization) - bounds drift even
   without revisits.
4. **Multi-sequence regression benchmark** - script `run_odometry` + evaluation across
   every configured sequence, so changes can be checked for regressions.

## Results

_Numbers and media below are from actual runs._

### Loop closure

Produced by adding `--slam-out` and `--map-out` to the `run_odometry` command, for example:

```bash
./build/release/run_odometry --config src/config/dataset_config.json --seq 00 \
  --out results/seq_00/trajectory_00.txt \
  --slam-out results/seq_00/trajectory_slam_00.txt --map-out results/seq_00/map_slam_00.ply \
  --gt <poses>/00.txt --calib <calib>/calib_velo_to_cam.txt
python3 scripts/plot_trajectory.py results/seq_00/trajectory_00.txt:odometry \
  results/seq_00/trajectory_slam_00.txt:loop-closed --gt <poses>/00.txt \
  --calib <calib>/calib_velo_to_cam.txt --output results/seq_00/loop_closure_00.png \
  --title "Sequence 00: odometry vs. loop-closed trajectory"
```

Trajectories and maps are gitignored because of their size, so regenerate them locally.
Revisit error compares the estimated and true relative pose at places visited twice.

| | Seq 00 odometry | Seq 00 loop-closed | Seq 05 odometry | Seq 05 loop-closed |
|---|---|---|---|---|
| Absolute trajectory error, RMSE (m) | 5.19 | **1.36** | 2.74 | **0.79** |
| Mean revisit error (m) | 7.97 | **0.78** | 4.51 | **0.23** |
| KITTI translation drift (%) | 0.716 | **0.693** | 0.629 | **0.562** |
| KITTI rotation drift (deg/100 m) | 0.393 | **0.343** | 0.340 | **0.279** |

**The map before and after**, at the revisit where odometry had drifted most. Sequence 00:

![Sequence 00: map before and after loop closure](results/seq_00/loop_closure_map_00.png)

Sequence 05:

![Sequence 05: map before and after loop closure](results/seq_05/loop_closure_map_05.png)

<details>
<summary>Sequence 05 animation</summary>

![Sequence 05: loop closure correcting the map](results/seq_05/loop_closure_05.gif)

</details>

These come from the `--loop-closure` ending of `visualize_odometry`, rendered offline at a
fixed frame rate. Points are colored by height, so mismatched colors on one street are
vertical drift. The full drives are on YouTube: [sequence 00](https://youtu.be/9lAJTbg0weo) and
[sequence 05](https://youtu.be/_e91abNOK60).

**Trajectories against ground truth:**

![Sequence 00: odometry and loop-closed trajectories vs. ground truth](results/seq_00/loop_closure_00.png)
![Sequence 05: odometry and loop-closed trajectories vs. ground truth](results/seq_05/loop_closure_05.png)

The remaining revisit error on sequence 00 appears to be mostly ground truth. In 37 sampled
loops that disagreed with it by over 0.6 m, a median 74% of structure points lay within
25 cm of the map at the ICP pose, against 19% at the ground-truth pose.

### Sequence 00

- **Command:**
  ```bash
  ./build/release/run_odometry --config src/config/dataset_config.json --seq 00 \
    --out results/seq_00/trajectory_00.txt --gt <poses>/00.txt --calib <calib>/calib_velo_to_cam.txt
  ```
- **Processed scans:** 4544 (0 load failures) · **Evaluated over:** 4541 poses
- **Metrics:**

  | Metric | Value |
  |---|---|
  | Mean relative translation error (m) | 0.0301007 |
  | RMSE relative translation error (m) | 0.0367493 |
  | Mean relative rotation error (deg) | 0.0980364 |
  | KITTI translation drift (%) | 0.716 |
  | KITTI rotation drift (deg/100 m) | 0.393 |
  | Absolute trajectory error, RMSE (m) | 5.19 |

- **Per-step error plot** (translation and rotation error at every scan, against the
  mean/RMSE lines above):

  ![Sequence 00: per-step translation and rotation error vs. ground truth](results/seq_00/evaluation_metrics_00.png)

  Outliers worth explaining:

  - **Periodic spikes:** these line up with sharp turns, where actual motion
    departs most from the constant-velocity prediction (see [Known Limitations](#known-limitations)).

  Generated with:
  ```bash
  python3 scripts/plot_evaluation_metrics.py results/seq_00/trajectory_00.txt \
    --gt <poses>/00.txt --calib <calib>/calib_velo_to_cam.txt \
    --output results/seq_00/evaluation_metrics_00.png
  ```

- **Trajectory plot** (estimated vs. ground truth, top-down):

  ![Sequence 00: estimated trajectory vs. ground truth](results/seq_00/gt_vs_kiss_icp_00.png)

  Generated with:
  ```bash
  python3 scripts/plot_trajectory.py results/seq_00/trajectory_00.txt \
    --gt <poses>/00.txt --calib <calib>/calib_velo_to_cam.txt \
    --output results/seq_00/gt_vs_kiss_icp_00.png
  ```
- **Odometry-only visualizer capture** (recorded before loop closure was added, so it shows odometry only;
  accumulated map, turbo height colormap, white trajectory,
  angle camera):

  ![Sequence 00: accumulated map and trajectory in visualize_odometry](results/seq_00/lidar_odometry_and_map_visualized_00.gif)

  **Full odometry-only video:**

  [![KISS-ICP KITTI Seq 00](https://img.youtube.com/vi/KpuFt6l73v8/0.jpg)](https://youtu.be/KpuFt6l73v8)

  <details>
  <summary>More screenshots</summary>

  ![Sequence 00 visualizer screenshot 1](results/seq_00/lidar_odometry_and_map_visualized_00_1.png)
  ![Sequence 00 visualizer screenshot 2](results/seq_00/lidar_odometry_and_map_visualized_00_2.png)
  ![Sequence 00 visualizer screenshot 3](results/seq_00/lidar_odometry_and_map_visualized_00_3.png)
  ![Sequence 00 visualizer screenshot 4](results/seq_00/lidar_odometry_and_map_visualized_00_4.png)
  ![Sequence 00 visualizer screenshot 5](results/seq_00/lidar_odometry_and_map_visualized_00_5.png)

  </details>

### Sequence 05

- **Processed scans:** 2762 (0 load failures) · **Evaluated over:** 2761 poses
- **Metrics:**

  | Metric | Value |
  |---|---|
  | Mean relative translation error (m) | 0.0222593 |
  | RMSE relative translation error (m) | 0.025211 |
  | Mean relative rotation error (deg) | 0.0645978 |
  | KITTI translation drift (%) | 0.629 |
  | KITTI rotation drift (deg/100 m) | 0.340 |
  | Absolute trajectory error, RMSE (m) | 2.74 |

## Development

### Build & Test (CMake Presets)

Most of the build time is Open3D, which only `visualize_odometry` uses. Add
`-DBUILD_VISUALIZER=OFF` to a configure command to skip both. CI does this, so it does not
check that the viewer compiles.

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

## License

Released under the [MIT License](LICENSE). Libraries in `thirdparty/` and the KITTI dataset
keep their own licenses.
