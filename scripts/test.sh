#!/usr/bin/env bash
# Usage: ./scripts/test.sh [preset]
# Preset defaults to "debug". Available: debug, asan, ubsan, tsan
set -euo pipefail

PRESET=${1:-debug}
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$PROJECT_DIR"

echo ">>> Testing: $PRESET"
if [[ "$PRESET" == "asan" ]]; then
  # LeakSanitizer conflicts with sandboxed test discovery in this environment
  ASAN_OPTIONS=detect_leaks=0 ctest --preset "$PRESET"
else
  ctest --preset "$PRESET"
fi
