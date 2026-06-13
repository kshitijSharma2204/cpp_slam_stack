# Project1 — KITTI C++ LiDAR (-IMU) Odometry/SLAM Stack

Goal
----
Build a production-structured C++ stack for:
- deterministic KITTI replay
- a bounded multithreaded pipeline
- LiDAR preprocessing and odometry
- later: IMU fusion / ESKF (optional SLAM)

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
