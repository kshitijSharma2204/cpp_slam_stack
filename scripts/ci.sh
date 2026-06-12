#!/usr/bin/env bash
# Runs the full build + test cycle for debug, ubsan, and asan in sequence.
# Stops immediately on the first failure.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

run() {
  local preset=$1
  echo ""
  echo "========================================"
  echo "  $preset"
  echo "========================================"
  "$SCRIPT_DIR/build.sh" "$preset"
  "$SCRIPT_DIR/test.sh"  "$preset"
}

run debug
run ubsan
run asan

echo ""
echo "========================================"
echo "  All presets passed."
echo "========================================"
