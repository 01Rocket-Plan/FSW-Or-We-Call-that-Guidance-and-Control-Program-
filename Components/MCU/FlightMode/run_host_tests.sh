#!/usr/bin/env bash
# FlightModeCore 主機測試（不需 F´）：SSS CP-* 移植＋架安檢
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
OUT="${TMPDIR:-/tmp}/mcu_flightmode_test"
echo "== FlightModeCore host（CXX=$CXX）=="
# shellcheck disable=SC2086
$CXX -std=c++14 -Wall -Wextra -Werror -O0 -I"$ROOT" \
  "$HERE/FlightModeCore.cpp" "$HERE/test/FlightModeCoreTest.cpp" -o "$OUT"
"$OUT"
# [FM-20] Issue #81：開機警告 LogicIncomplete 不再列 FM-20（只剩中止來源 PIL）
echo "== CP-LOGIC-INCOMPLETE（FlightMode.fpp）=="
LI="$(grep -E '^[[:space:]]*event LogicIncomplete' "$HERE/FlightMode.fpp")"
if [ -z "$LI" ] || echo "$LI" | grep -q 'FM-20'; then echo "  FAIL LogicIncomplete 還列 FM-20（或找不到事件）"; exit 1; fi
if ! echo "$LI" | grep -q 'PIL'; then echo "  FAIL LogicIncomplete 少了中止來源 PIL"; exit 1; fi
echo "CP-LOGIC-INCOMPLETE: PASS"
OUT_BI="${TMPDIR:-/tmp}/mcu_breakwire_interlock_test"
echo "== BreakwireInterlock host（CXX=$CXX）=="
# shellcheck disable=SC2086
$CXX -std=c++14 -Wall -Wextra -Werror -O0 -I"$ROOT" \
  "$HERE/BreakwireDriver/BreakwireInterlockCore.cpp" \
  "$HERE/FlightModeCore.cpp" \
  "$ROOT/Components/Wireless/PadLink/PadLinkCodec.cpp" \
  "$ROOT/Components/Wireless/UmbilicalLink/UmbilicalLinkCore.cpp" \
  "$ROOT/Components/Power/NvFlags/NvFlagsCore.cpp" \
  "$HERE/test/BreakwireInterlockTest.cpp" \
  -o "$OUT_BI"
"$OUT_BI"
