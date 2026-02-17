# Project1 — KITTI C++ LiDAR (-IMU) Odometry/SLAM Stack

Goal
----
- Build a production-structured C++ stack with:
- Deterministic KITTI replay
- Bounded multithread pipeline (next)
- LiDAR preprocessing and odometry
- Later: IMU fusion / ESKF (optional SLAM)

Current Status
-----------
### Completed
- KITTI data loader (timestamps + velodyne scans)
- JSON-based dataset configuration
- ReplayClock (speed control, pause/resume)
- ReplayScheduler (deterministic ordering, stop support)
- Unit + integration tests (GoogleTest)

### Next
- M4: Multithreaded pipeline + bounded queue + backpressure

Constraints
-----------
- No ROS
- No unbounded queues
- Explicit backpressure / drop policy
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
```bash
cmake --preset asan
cmake --build --preset asan
ctest --preset asan
```

### UndefinedBehaviorSanitizer (UBSan)
```bash
cmake --preset ubsan
cmake --build --preset ubsan
ctest --preset ubsan
```

### ThreadSanitizer (TSan)
Note: (Used starting M4 when threads are introduced)
```bash
cmake --preset tsan
cmake --build --preset tsan
ctest --preset tsan
```

Project Structure (Early)
-------------------------
- src/        Core library (loader, replay)
- tests/      Unit + integration tests
- apps/       Executables (future)
- cmake/      CMake helpers (if needed)
- thirdparty/ Submodules (googletest, nlohmann_json)

Notes
-----
- Replay is deterministic and time-driven via ReplayClock.
- ReplayScheduler enforces ordered emission with stop support.
- Integration tests use real KITTI data via dataset_config.json.
- M4 introduces bounded queues and multithreading.
