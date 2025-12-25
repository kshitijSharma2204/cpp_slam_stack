# Project1 — KITTI C++ LiDAR (-IMU) Odometry/SLAM Stack

Goal
----
Build a production-structured C++ stack with deterministic KITTI replay, a bounded multithread pipeline, LiDAR preprocessing and odometry, and later IMU fusion/ESKF (optional SLAM).

Constraints
-----------
- No ROS
- No unbounded queues
- Explicit backpressure / drop policy
- Instrumentation is mandatory

Environment
-----------
- OS: Ubuntu 24.04
- Compiler: clang++
- C++ Standard: C++20
- Build system: CMake + Ninja

Build & Test (CMake Presets)
----------------------------

Debug
-----
cmake --preset debug
cmake --build --preset debug
ctest --preset debug

AddressSanitizer (ASan)
----------------------
cmake --preset asan
cmake --build --preset asan
ctest --preset asan

UndefinedBehaviorSanitizer (UBSan)
---------------------------------
cmake --preset ubsan
cmake --build --preset ubsan
ctest --preset ubsan

ThreadSanitizer (TSan)
---------------------
Note: meaningful once multithreading stages are introduced.

cmake --preset tsan
cmake --build --preset tsan
ctest --preset tsan

Project Structure (Early)
-------------------------
- src/     Core library code
- tests/   Unit tests (GoogleTest)
- apps/    Executables (added in later milestones)
- cmake/   Reusable CMake modules (if needed)

Notes
-----
- Compiler warnings are treated as errors.
- Sanitizers are enabled via presets and CMake options.
- Deterministic behavior and bounded memory are first-class goals.
