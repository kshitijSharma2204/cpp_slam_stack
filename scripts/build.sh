#!/usr/bin/env bash
# Usage: ./scripts/build.sh [preset]
# Preset defaults to "debug". Available: debug, release, asan, ubsan, tsan
set -euo pipefail

PRESET=${1:-debug}
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$PROJECT_DIR"

echo ">>> Configuring: $PRESET"
cmake --preset "$PRESET"

echo ">>> Building: $PRESET"
cmake --build --preset "$PRESET"
