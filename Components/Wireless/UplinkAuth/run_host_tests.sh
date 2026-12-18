#!/usr/bin/env bash
# Host unit tests for UplinkAuth core (HMAC + anti-replay) and UplinkPipeline (deframe + abort + ACK).
# No F´ required. Prefer zig c++ when system c++ is unavailable: CXX="python-zig c++"
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
UA="$ROOT/Components/Wireless/UplinkAuth"
FR="$ROOT/Components/Wireless/Framer"
if [ -n "${CXX:-}" ]; then :
elif command -v c++ >/dev/null 2>&1; then CXX=c++
elif command -v g++ >/dev/null 2>&1; then CXX=g++
elif command -v python-zig >/dev/null 2>&1; then CXX="python-zig c++"
else CXX="python3 -m ziglang c++"
fi

EXTRA_FLAGS="${CXXFLAGS:-}"

echo "== UplinkAuth host (HMAC + anti-replay) =="
# shellcheck disable=SC2086
$CXX -std=c++14 $EXTRA_FLAGS -DHOST_TEST_MAIN -I"$ROOT" -Wall -Wextra -I"$UA" \
  "$UA/test/UplinkAuthHostTest.cpp" \
  "$UA/UplinkAuthCore.cpp" \
  "$UA/HmacSha256.cpp" \
  -o /tmp/uplinkauth_host_test
/tmp/uplinkauth_host_test

echo "== UplinkPipeline host (deframe + HMAC + anti-replay + idempotent abort + ACK) =="
# shellcheck disable=SC2086
$CXX -std=c++14 $EXTRA_FLAGS -DHOST_TEST_MAIN -I"$ROOT" -Wall -Wextra -I"$UA" -I"$FR" \
  "$UA/test/UplinkPipelineHostTest.cpp" \
  "$UA/UplinkPipelineCore.cpp" \
  "$UA/UplinkAuthCore.cpp" \
  "$UA/HmacSha256.cpp" \
  "$FR/FramerCore.cpp" \
  -o /tmp/uplinkpipeline_host_test
/tmp/uplinkpipeline_host_test

echo "ALL UPLINKAUTH HOST TESTS PASSED"
