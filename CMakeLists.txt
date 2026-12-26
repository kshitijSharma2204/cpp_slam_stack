cmake_minimum_required(VERSION 3.28)

project(Project1 LANGUAGES C CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


# ---------------------------------
# Options (driven by presets)
# ---------------------------------
option(ENABLE_ASAN "Enable AddressSanitizer" OFF)
option(ENABLE_UBSAN "Enable UndefinedBehaviorSanitizer" OFF)
option(ENABLE_TSAN "Enable ThreadSanitizer" OFF)
option(BUILD_VISUALIZER "Build visualize_odometry, which compiles Open3D from source" ON)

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
add_library(slam_stack_core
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
  src/odometry/Registration.cpp
  src/mapping/KeyframeStore.cpp
  src/mapping/MapExport.cpp
  src/mapping/MapMorph.cpp
  src/loop_closure/ScanContext.cpp
  src/loop_closure/LoopDetector.cpp
  src/loop_closure/SlamBackEnd.cpp
  src/pose_graph/PoseGraph.cpp
  src/pose_graph/TrajectoryCorrection.cpp
  src/evaluation/TrajectoryIO.cpp
  src/evaluation/TrajectoryEvaluator.cpp
)
target_include_directories(slam_stack_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(slam_stack_core PUBLIC project_options project_warnings)

# -----------------------
# Tests (GoogleTest)
# -----------------------

add_subdirectory(thirdparty/googletest)
add_subdirectory(thirdparty/nlohmann_json)
add_subdirectory(thirdparty/eigen)
add_subdirectory(thirdparty/sophus)
add_subdirectory(thirdparty/robin-map)

if(BUILD_VISUALIZER)
  # Open3D: force its build options before add_subdirectory() runs, since option()
  # inside Open3D's own CMakeLists only takes effect if the cache variable isn't
  # already set. BUILD_GUI is off because it pulls in Filament, whose prebuilt binary
  # requires libc++ (not installed on this system) - the classic Visualizer API we use
  # for point-cloud/trajectory rendering lives in a separate module and doesn't need it.
  set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(BUILD_PYTHON_MODULE OFF CACHE BOOL "" FORCE)
  set(BUILD_UNIT_TESTS OFF CACHE BOOL "" FORCE)
  set(BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)
  set(BUILD_CUDA_MODULE OFF CACHE BOOL "" FORCE)
  set(BUILD_GUI OFF CACHE BOOL "" FORCE)
  add_subdirectory(thirdparty/open3d)
endif()

# Sophus's own headers trigger -Wgnu-zero-variadic-macro-arguments under this project's
# -Wpedantic -Werror. Treat its include directories as system includes so the compiler
# suppresses warnings originating there, without weakening -Werror for our own code.
get_target_property(SOPHUS_INTERFACE_INCLUDES sophus INTERFACE_INCLUDE_DIRECTORIES)
set_target_properties(sophus PROPERTIES
  INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${SOPHUS_INTERFACE_INCLUDES}"
)

if(BUILD_VISUALIZER)
  # Same treatment for Open3D's headers, for the same reason.
  get_target_property(OPEN3D_INTERFACE_INCLUDES Open3D INTERFACE_INCLUDE_DIRECTORIES)
  set_target_properties(Open3D PROPERTIES
    INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${OPEN3D_INTERFACE_INCLUDES}"
  )
endif()

# Eigen's TridiagonalEigenSolver.h has an assert-only variable that becomes unused
# once NDEBUG strips the assert - only visible in Release builds (-DNDEBUG). Same fix.
get_target_property(EIGEN_INTERFACE_INCLUDES eigen INTERFACE_INCLUDE_DIRECTORIES)
set_target_properties(eigen PROPERTIES
  INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${EIGEN_INTERFACE_INCLUDES}"
)

# Preemptively the same treatment for robin_map, matching every other third-party
# dependency above - avoids a repeat of the Eigen Release-build surprise.
get_target_property(ROBIN_MAP_INTERFACE_INCLUDES robin_map INTERFACE_INCLUDE_DIRECTORIES)
set_target_properties(robin_map PROPERTIES
  INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${ROBIN_MAP_INTERFACE_INCLUDES}"
)

include(CTest)
enable_testing()

target_link_libraries(slam_stack_core
  PUBLIC
    project_options
    project_warnings
    nlohmann_json::nlohmann_json
    Eigen3::Eigen
    Sophus::Sophus
    tsl::robin_map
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
  tests/config/unit_test_config_reader.cpp
  tests/mapping/unit_test_keyframe_store.cpp
  tests/mapping/unit_test_map_export.cpp
  tests/mapping/unit_test_map_morph.cpp
  tests/loop_closure/unit_test_scan_context.cpp
  tests/loop_closure/unit_test_loop_detector.cpp
  tests/pose_graph/unit_test_pose_graph.cpp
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
  slam_stack_core 
  GTest::gtest_main
)

target_include_directories(integration_tests PRIVATE 
  ${CMAKE_SOURCE_DIR}/src/
)
target_link_libraries(integration_tests 
  PRIVATE 
  slam_stack_core 
  GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(unit_tests)
gtest_discover_tests(integration_tests)

# -----------------------
# Apps
# -----------------------
add_executable(run_odometry apps/run_odometry.cpp)
target_link_libraries(run_odometry PRIVATE slam_stack_core)

if(BUILD_VISUALIZER)
  add_executable(visualize_odometry apps/visualize_odometry.cpp)
  target_link_libraries(visualize_odometry PRIVATE slam_stack_core Open3D::Open3D)
  # Open3D's static-library build (our config: BUILD_SHARED_LIBS=OFF, BUILD_PYTHON_MODULE=OFF)
  # compiles itself with -fsanitize=safe-stack (see Open3DMakeHardeningFlags.cmake). That flag
  # must also reach this executable's own link step, or __safestack_unsafe_stack_ptr - defined
  # by the safe-stack runtime the flag pulls in - is left undefined.
  if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(visualize_odometry PRIVATE -fsanitize=safe-stack)
    target_link_options(visualize_odometry PRIVATE -fsanitize=safe-stack)
  endif()
endif()
