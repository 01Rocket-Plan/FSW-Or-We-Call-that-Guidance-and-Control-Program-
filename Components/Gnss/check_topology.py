#!/usr/bin/env python3
# 靜態檢查：PINMAP.md 的兩級 GNSS 腳位，以及兩個部署中 GNSS 的實例、ID 與連線。
import re
import sys
from pathlib import Path

root = Path(__file__).resolve().parents[2]
errors = []

def need(cond, msg):
    # 收集所有錯誤後一次印出，方便審查。
    if not cond:
        errors.append(msg)

pinmap = (root / "docs/hardware/PINMAP.md").read_text()
for d in ("DsMcu", "UsMcu"):
    # 取出該部署的腳位表章節。
    m = re.search(r"^## \d+\. " + d + r".*?$(.*?)(?=^## )", pinmap, re.M | re.S)
    need(m is not None, d + ": PINMAP 找不到章節")
    if m:
        sec = m.group(1)
        need("| 17 | GNSS UART1 TX → GNSS RX | UART1 | 輸出 | 分配 |" in sec, d + ": PINMAP TX 不符")
        need("| 18 | GNSS UART1 RX ← GNSS TX | UART1 | 輸入 | 分配 |" in sec, d + ": PINMAP RX 不符")

    top = root / "Deployments" / d / "Top"
    def code(name):
        # 去除 FPP 註解，只檢查實際連線。
        return "\n".join(line.split("#", 1)[0] for line in (top / name).read_text().splitlines())

    instances = code("instances.fpp")
    topology = code("topology.fpp")
    need(re.search(r"instance gnssDriver: Components\.GnssDriver base id 0x5000\b", instances), d + ": GNSS 實例或 ID 不符")
    need(re.search(r"^\s*instance gnssDriver\s*$", topology, re.M), d + ": 拓樸缺少 gnssDriver")

    # 收集所有進出於 gnssDriver 的連線，只允許排程與預定的輸出。
    actual = []
    for line in topology.splitlines():
        if "->" in line and re.search(r"\bgnssDriver\b", line):
            actual.append(" ".join(line.split()))
    outputs = sorted(x for x in actual if x.startswith("gnssDriver."))
    # DsMcu：兩個輸出都未接；UsMcu：[0] 接 tlmSend，[1] 接既有 sdLogger。
    expected = [] if d == "DsMcu" else ["gnssDriver.fixOut[0] -> tlmSend.gnssIn", "gnssDriver.fixOut[1] -> sdLogger.gnssIn"]
    need(outputs == expected, d + ": GNSS 輸出連線不符: " + repr(outputs))
    inputs = [x for x in actual if not x.startswith("gnssDriver.")]
    need(len(inputs) == 1 and re.fullmatch(r"rg100Hz\.RateGroupMemberOut\[\d+\] -> gnssDriver\.schedIn", inputs[0]),
         d + ": GNSS 排程連線不符: " + repr(inputs))

    # Issue #87：P0 入口維持未接線。
    need(not re.search(r"->\s*comQueue\.comIn\[0\]", topology), d + ": Issue #87 的 P0 被接線")

    cpp = (top / (d + "Topology.cpp")).read_text()
    need("gnssDriver.configureHardware(Gnss::k" + d + "Uart)" in cpp, d + ": 未呼叫本級硬體初始化")

if errors:
    for e in errors:
        print("FAIL", e)
    sys.exit(1)
print("GNSS topology check: ALL PASS (DsMcu, UsMcu)")
