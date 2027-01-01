# GnssDriver

- 範圍：TEL0157 `gnssDriver`（真驅動）＋ `gnssDriverSim`，`fixOut`（GnssFix v0.2）
- 安裝位置：DsMcu、UsMcu 兩個 ESP32-S3 部署都已加入 `gnssDriver`（見文末）
- Base ID：`0x5000`（docs/conventions.md）；Sim `0x5080`。先前暫定 `0x0A00` 已作廢。
- 核心 `GnssCore` 與 F´ 無關，可主機單測；`schedIn`＝**rg100Hz**（10 ms）。**整數 tick 分頻**：`pollPeriodTicks = POLL_*_MS / rgPeriod_ms` → 預設 10／100／200；每 poll 一次 UART；不 sleep。

## Edward 2026-11-02 失鎖表（C6／E4）

| Stage | Poll | 自 last-good 邊界 |
|---|---|---|
| TRACKING | 100 ms | continuous |
| REACQ_FAST（失鎖） | 100 ms | 0 → **15 s** |
| REACQ_MED | 1000 ms | 15 → **25 s** |
| REACQ_SLOW | 2000 ms | 25 → **55 s** |
| FIX_FAILED | （續用 SLOW） | ≥ 55 s |

- **55 s 時鐘從最後一次合格 GGA 起算**（中斷真正開始的時刻）。`LOSS_NO_GGA_S` 偵測耗時算進 REACQ_FAST。
- 任一段成功 → **TRACKING**。進 `FIX_FAILED` 發一次：「請檢察環境開放條件以利天線運作」。
- 開機 `ACQ` ≤ **300 s**；逾時 → 一次 `INIT_ACQ_TIMEOUT` 後進 **FIX_FAILED**（維持 READY、SLOW 輪詢；可恢復）。**不**因 ACQ 逾時進 FAULT（A1）。`BUS_ERROR`／`SELFTEST_FAIL` 仍 → FAULT。
- **輸出／seq**：每次發出的 fix 都 `++seq`（有輸出才遞增）。新 GGA → 立刻發一筆；無新 GGA 的重鎖／靜默 → 最多 **1 Hz** 降級（`posValid=false`、`dataAge`↑）。
- **讀取緩衝 2048 B**：9600 8N1 → 960 B/s；2 s 含 GSV ≈ 1920 B，2048 留餘量。仍每 poll 一次 bus read。
- **C6**：不自己中止；`fixOut` 只允許接 tlm／sdLogger；目前實際接線見文末。
- **prmDb**：`HDOP_MAX`、`POLL_*_MS`、`REACQ_*_S`、`INIT_ACQ_TIMEOUT_S`、`SELFTEST_TIMEOUT_S`、`LOSS_NO_GGA_S`、`STUCK_POLLS`。
- 遙測含 **`LockStage`**。

假設見 `GnssCore.hpp`（A1–A6）。閘門只引 **C6**／**E4** ID；原文不進 repo。

## 註釋

核心／Driver／FPP／Sim／host 測試含繁中「為何」註釋：LockStage 與 DrvState 轉換、prm 門檻與單位、整數 tick 分頻、emit／seq、C6 硬／軟故障分流、2048 緩衝、各 T1–T12 驗證點。

## ESP32-S3 接線與部署（依 `docs/hardware/PINMAP.md`，main `fad283e`）

正式 PCB 上 DsMcu、UsMcu 各有一顆 GNSS。腳位常數放在 `GnssPins.hpp`，兩級各存一份。

| 部署 | MCU | UART | MCU TX（輸出 → GNSS RX） | MCU RX（輸入 ← GNSS TX） |
|---|---|---|---|---|
| DsMcu | ESP32-S3 | UART1 | GPIO17 | GPIO18 |
| UsMcu | ESP32-S3 | UART1 | GPIO17 | GPIO18 |

- **型號 TBD**：兩級暫時都沿用 TEL0157 與既有 NMEA 解析；各級最終型號由 Edward 決定。GNSS 天線位置也尚未決定。
- **鮑率**：PINMAP.md 未指定鮑率與資料格式，沿用既有的 9600、8N1。PINMAP 沒有分配 RTS／CTS，所以關閉流量控制。
- 兩個部署都在 `configureTopology()` 呼叫各自的硬體初始化。ESP32-S3 上由 Core 每次輪詢時非阻塞讀取硬體 UART 一次；初始化失敗或讀取錯誤會讓 GNSS 驅動進 `FAULT`，不中止飛行。其他 ESP 晶片編譯此驅動會報錯。
- Linux SIL 不開硬體；兩個部署用的是真驅動 `gnssDriver`（`0x5000`），沒有接 `uartRecv`，也沒有部署 `gnssDriverSim`，所以 SIL 不會自行產生 GNSS 定位；未注入資料時，`SELFTEST_TIMEOUT_S` 到時會依既有行為進入 `FAULT`（SELFTEST_FAIL）。外部注入的 `uartRecv` 仍保留給主機使用；真機模式下忽略外部注入。

`GnssDriver` 與 `GnssDriverSim` 的 `fixOut` 改為兩個輸出索引，同一筆定位只送到已接線的索引：`[0]` 用於遙測，`[1]` 用於 SD 紀錄。部署使用真驅動 `gnssDriver`，沒有部署 `gnssDriverSim`。

| 部署 | `gnssDriver.fixOut[0]`（遙測） | `gnssDriver.fixOut[1]`（紀錄） |
|---|---|---|
| DsMcu | **未接線** | **未接線** |
| UsMcu | `tlmSend.gnssIn` | `sdLogger.gnssIn`（既有的 `SdLoggerSim`，`0x2080`） |

- UsMcu 的定位會同時送到自訂 `tlmSend` 經 WiFi 下行，並寫入模擬 SD。DsMcu 的 `tlmSend` 也有 `gnssIn` 埠，但 DsMcu 的 `fixOut[0]` 尚未接上；DsMcu 也沒有 `sdLogger`。因此 DsMcu 的 GNSS 定位目前只更新 `gnssDriver` 自己的標準 F´ 遙測，不會傳給其他元件。
- 所有 GNSS 定位都不接 estimator。Issue #87 的 P0（`comQueue.comIn[0]`）與 `tlmIn` 未變更。
- 標準 F´ 遙測（`gnssDriver.tlmOut`）由拓樸既有的遙測連線送到 `CdhCore.tlmSend`，不是自訂的 `Components.TlmSend`；事件、指令與參數也由既有的對應連線處理。

### 驗證方式

- `bash Components/Gnss/run_host_tests.sh`：既有 T9（Sim）、T1–T12，以及新增的兩級腳位測試與拓樸靜態檢查。
- `python3 Components/Gnss/check_topology.py`：獨立的靜態檢查，不屬於建置流程。
- 硬體 UART 尚未在 ESP32-S3 實機上驗證；repo 目前的兩個 MCU 部署建置仍是 Linux SIL。
