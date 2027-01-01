#!/usr/bin/env bash
# LinkDriverCore 主機快速自測（不需 F´）
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
L="$ROOT/Components/Wireless/LinkDriverCore"
BIN="${TMPDIR:-/tmp}/link_driver_core_host_test"

${CXX:-g++} -std=c++14 -Wall -Wextra -Werror ${CXXFLAGS:-} \
  -DHOST_TEST_MAIN \
  -I"$ROOT" \
  "$L/LinkDriverCore.cpp" \
  "$L/test/LinkDriverCoreHostTest.cpp" \
  -o "$BIN"

"$BIN"
