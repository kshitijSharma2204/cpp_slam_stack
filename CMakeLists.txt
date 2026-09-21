cmake_minimum_required(VERSION 3.28)

project(Project1 LANGUAGES C CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


# ---------------------------------
# Options (driven by presets)
# ---------------------------------
option(ENABLE_ASAN "Enable AddressSanitizer" OFF)
option(ENABLE_UBSAN "Enable UndefinedBehaviorSanitizer" OFF)
option(ENABLE_TSAN "Enable ThreadSanitizer" OFF)

if (ENABLE_TSAN AND (ENABLE_ASAN OR ENABLE_UBSAN))
  message(FATAL_ERROR "TSan cannot be combined with ASan/UBSan. Use a separate preset.")
endif()

# ---------------------------------
# Global-ish hygiene (keep minimal; prefer target-based below)
# ---------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# -----------------------
# Interface targets to propagate flags cleanly
# -----------------------
add_library(project_options INTERFACE)
add_library(project_warnings INTERFACE)

target_compile_features(project_options INTERFACE cxx_std_20)

# Warnings-as-errors
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
  target_compile_options(project_warnings INTERFACE
    -Wall -Wextra -Wpedantic -Werror
  )
endif()

# -----------------------
# Sanitizers (toggle via presets)
# -----------------------
set(_SAN_FLAGS "")
if(ENABLE_ASAN)
  list(APPEND _SAN_FLAGS address)
endif()
if(ENABLE_UBSAN)
  list(APPEND _SAN_FLAGS undefined)
endif()
if(ENABLE_TSAN)
  list(APPEND _SAN_FLAGS thread)
endif()

if(_SAN_FLAGS)
  list(JOIN _SAN_FLAGS "," _SAN_FLAGS_JOINED)
  target_compile_options(project_options INTERFACE
    -fno-omit-frame-pointer
    -fsanitize=${_SAN_FLAGS_JOINED}
  )
  target_link_options(project_options INTERFACE
    -fsanitize=${_SAN_FLAGS_JOINED}
  )
endif()

# -----------------------
# Core library
# -----------------------
add_library(core
  src/kitti/DataLoader.cpp
  src/kitti/TimestampParser.cpp
  src/kitti/OxtsLoader.cpp
  src/kitti/CalibParser.cpp
  src/config/ConfigReader.cpp
  src/preprocessor/Preprocessor.cpp
  src/replay/ReplayClock.cpp
  src/replay/ReplayScheduler.cpp
  src/pipeline/Producer.cpp
  src/pipeline/Consumer.cpp
  src/pipeline/PipelineRunner.cpp
  src/deskew/Deskew.cpp
  src/odometry/VoxelMap.cpp
  src/odometry/VoxelDownsample.cpp
  src/odometry/AdaptiveThreshold.cpp
  src/odometry/Odometry.cpp
  src/evaluation/TrajectoryIO.cpp
  src/evaluation/TrajectoryEvaluator.cpp
)
target_include_directories(core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(core PUBLIC project_options project_warnings)

# -----------------------
# Tests (GoogleTest)
# -----------------------

add_subdirectory(thirdparty/googletest)
add_subdirectory(thirdparty/nlohmann_json)
add_subdirectory(thirdparty/eigen)
add_subdirectory(thirdparty/sophus)

# Sophus's own headers trigger -Wgnu-zero-variadic-macro-arguments under this project's
# -Wpedantic -Werror. Treat its include directories as system includes so the compiler
# suppresses warnings originating there, without weakening -Werror for our own code.
get_target_property(SOPHUS_INTERFACE_INCLUDES sophus INTERFACE_INCLUDE_DIRECTORIES)
set_target_properties(sophus PROPERTIES
  INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${SOPHUS_INTERFACE_INCLUDES}"
)

include(CTest)
enable_testing()

target_link_libraries(core
  PUBLIC
    project_options
    project_warnings
    nlohmann_json::nlohmann_json
    Eigen3::Eigen
    Sophus::Sophus
)

add_executable(unit_tests
  tests/kitti_loader/unit_test_data_loader.cpp
  tests/pipeline/unit_test_bounded_queue.cpp
  tests/preprocessor/unit_test_preprocessor.cpp
  tests/replay/unit_test_replay_clock.cpp
  tests/deskew/unit_test_deskew.cpp
  tests/odometry/unit_test_voxel_map.cpp
  tests/odometry/unit_test_voxel_downsample.cpp
  tests/odometry/unit_test_adaptive_threshold.cpp
  tests/odometry/unit_test_odometry.cpp
  tests/evaluation/unit_test_trajectory_io.cpp
  tests/evaluation/unit_test_trajectory_evaluator.cpp
)
add_executable(integration_tests
  tests/pipeline/integration_test_pipeline_runner.cpp
  tests/preprocessor/integration_test_preprocessor.cpp
  tests/replay/integration_test_replay_scheduler.cpp
)

target_include_directories(unit_tests PRIVATE 
  ${CMAKE_SOURCE_DIR}/src/
)
target_link_libraries(unit_tests 
  PRIVATE 
  core 
  GTest::gtest_main
)

target_include_directories(integration_tests PRIVATE 
  ${CMAKE_SOURCE_DIR}/src/
)
target_link_libraries(integration_tests 
  PRIVATE 
  core 
  GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(unit_tests)
gtest_discover_tests(integration_tests)

# -----------------------
# Apps
# -----------------------
add_executable(run_odometry apps/run_odometry.cpp)
target_link_libraries(run_odometry PRIVATE core)
