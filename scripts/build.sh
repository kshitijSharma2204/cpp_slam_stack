#!/usr/bin/env bash
# Usage: ./scripts/build.sh [preset] [extra cmake configure args, e.g. -DBUILD_VISUALIZER=OFF]
# Preset defaults to "debug". Available: debug, release, asan, ubsan, tsan
# Set BUILD_JOBS to limit parallel compiles; some files need over 3 GB of memory each.
set -euo pipefail

PRESET=${1:-debug}
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$PROJECT_DIR"

echo ">>> Configuring: $PRESET"
cmake --preset "$PRESET" "${@:2}"

echo ">>> Building: $PRESET"
cmake --build --preset "$PRESET" ${BUILD_JOBS:+--parallel "$BUILD_JOBS"}
