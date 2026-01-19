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
  src/config/ConfigReader.cpp
)
target_include_directories(core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(core PUBLIC project_options project_warnings)

# -----------------------
# Tests (GoogleTest)
# -----------------------
include(CTest)
enable_testing()

include(FetchContent)
FetchContent_Declare(
  googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG        v1.14.0
)

FetchContent_Declare(
  nlohmann_json
  GIT_REPOSITORY https://github.com/nlohmann/json.git
  GIT_TAG        v3.11.3
)
FetchContent_MakeAvailable(nlohmann_json)

target_link_libraries(core
  PUBLIC
    project_options
    project_warnings
    nlohmann_json::nlohmann_json
)

# Keep it lean; avoids installing gtest and avoids gmock unless you use it.
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(unit_tests
  tests/kitti_loader/unit_test_kitti_data_loader.cpp
)
target_include_directories(unit_tests PRIVATE 
  ${CMAKE_SOURCE_DIR}/src/kitti
)
target_link_libraries(unit_tests PRIVATE 
  core GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(unit_tests)