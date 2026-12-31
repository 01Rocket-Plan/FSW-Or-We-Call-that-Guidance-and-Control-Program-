#!/usr/bin/env bash
# PlatformCore＋Esp32S3Pins 主機測試（不需 F´）
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/../../.." && pwd)"
# 編譯器：先用 $CXX；再找 c++／g++／clang++；最後退回 python 的 ziglang（同 tools/GDS）
if [ -n "${CXX:-}" ]; then :
elif command -v c++ >/dev/null 2>&1; then CXX=c++
elif command -v g++ >/dev/null 2>&1; then CXX=g++
elif command -v clang++ >/dev/null 2>&1; then CXX=clang++
elif command -v python3 >/dev/null 2>&1 && python3 -c "import ziglang" 2>/dev/null; then CXX="python3 -m ziglang c++"
elif command -v python >/dev/null 2>&1 && python -c "import ziglang" 2>/dev/null; then CXX="python -m ziglang c++"
else echo "找不到 C++ 編譯器：請安裝 g++／clang++，或 pip install ziglang，或設定 CXX" >&2; exit 1; fi
OUT="${TMPDIR:-/tmp}/mcu_platform_test"
echo "== PlatformCore host（CXX=$CXX）=="
# shellcheck disable=SC2086
$CXX -std=c++14 -Wall -Wextra -Werror -O0 -I"$ROOT" \
  "$HERE/PlatformCore.cpp" "$HERE/test/PlatformCoreTest.cpp" -o "$OUT"
"$OUT"

# M1：ESP32-S3 腳位表，三種編譯各跑一次（不選級／選 DsMcu／選 UsMcu）
for stage in NONE DS US; do
  DEF=""
  [ "$stage" = DS ] && DEF="-DMCU_ESP32S3_STAGE_DS=1"
  [ "$stage" = US ] && DEF="-DMCU_ESP32S3_STAGE_US=1"
  OUTP="${TMPDIR:-/tmp}/mcu_esp32s3_pins_test_${stage}"
  echo "== Esp32S3Pins host（選級 ${stage}，CXX=$CXX）=="
  # shellcheck disable=SC2086
  $CXX -std=c++14 -Wall -Wextra -Werror -O0 $DEF -I"$ROOT" \
    "$HERE/test/Esp32S3PinsTest.cpp" -o "$OUTP"
  "$OUTP"
done
