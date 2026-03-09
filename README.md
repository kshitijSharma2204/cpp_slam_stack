# Project1 — KITTI C++ LiDAR (-IMU) Odometry/SLAM Stack

Goal
----
Build a production-structured C++ stack for:
- deterministic KITTI replay
- a bounded multithreaded pipeline
- LiDAR preprocessing and odometry
- later: IMU fusion / ESKF (optional SLAM)

Current Status
-----------
### Completed
- KITTI data loader (timestamps + velodyne scans)
- JSON-based dataset configuration
- ReplayClock (speed control, pause/resume)
- ReplayScheduler (deterministic ordering, external stop callback)
- Bounded multithreaded pipeline (`PipelineRunner` + bounded queue)
- Pipeline instrumentation (load / queue wait / process timing, processed count, stop reason)
- Unit + integration tests (GoogleTest)
- ASan + UBSan validation

### Next
- M4b: Pipeline architecture refactor (explicit producer / consumer split)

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

Build & Test (CMake Presets)
----------------------------

### Debug
```bash
cmake --preset debug
cmake --build --preset debug
ctest --preset debug
```

### AddressSanitizer (ASan)
Leak detection is disabled in this environment because LeakSanitizer conflicts with sandboxed test discovery.
```bash
cmake --preset asan
cmake --build --preset asan
ASAN_OPTIONS=detect_leaks=0 ctest --preset asan
```

### UndefinedBehaviorSanitizer (UBSan)
```bash
cmake --preset ubsan
cmake --build --preset ubsan
ctest --preset ubsan
```

### ThreadSanitizer (TSan)
Available for concurrency debugging; not part of the current M4 validation pass.
```bash
cmake --preset tsan
cmake --build --preset tsan
ctest --preset tsan
```

Project Structure
-----------------
- src/        Core library (loader, replay, pipeline)
- tests/      Unit + integration tests (loader, replay, pipeline)
- apps/       Executables (future)
- cmake/      CMake helpers (if needed)
- thirdparty/ Submodules (googletest, nlohmann_json)

Notes
-----
- Replay is deterministic and time-driven via ReplayClock.
- ReplayScheduler enforces ordered emission with external stop control.
- Integration tests use real KITTI data via dataset_config.json.
- PipelineRunner provides bounded producer/consumer execution and metrics reporting.
