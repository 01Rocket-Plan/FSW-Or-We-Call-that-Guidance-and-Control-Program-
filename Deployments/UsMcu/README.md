# UsMcuDeployment

US 飛控 MCU（獨立板）。**不含控制律**：不安裝 Controller、ActuatorMgr、尾翼 ServoDriver，也不接級間分離。只管上級飛行模式（role `US`）、MPU6050／DHT22 記錄、SD 紀錄、與 WiFi 遙測下行。

## 速率群組（基準時鐘 1 ms）
| 群組 | 成員 |
|---|---|
| rg1kHz | `usBreakwire`（[0]，GPIO21 斷線讀取）→ `flightMode`（[1]，role US）→ `chuteServoDriverSim`（[2]，上級開傘 SG90）→ `platform`（[3]，最後，踢狗） |
| rg100Hz | `usMpu6050`（[0]）→ `sdLogger`（[1]，flush；寫入在 schedIn，輸入埠只進佇列、不擋 100 Hz）→ `gnssDriver`（[2]）→ `tlmSend`（[3]）→ `comQueue`（[4]）→ `linkDriver`（[5]） |
| rg1Hz | CdhCore.tlmSend、fileDownlink、systemResources、ComCcsds.comQueue、aggregator、cmdDisp、health、commsBufferManager、`usDht22`（元件規範：偶數 tick 觸發、下一 tick 解碼，每 2 s 一筆；不可接 rg100Hz） |

## 實例與 Base ID
F´ 標準 0x0100–0x0800（同 DsMcu）。子拓樸 CdhCore／ComCcsds／FileHandling 用 F´ v4.4.1 預設段。

| 實例 | 型別 | Base ID |
|---|---|---|
| platform | Mcu.Platform | 0x1000 |
| flightMode | Mcu.FlightMode（`setDeploymentRole(US)`） | 0x1400 |
| usBreakwire | Mcu.BreakwireDriver（讀 `flightMode.usBreakwireGpio()`，預設 GPIO21；SIL 用 `SimBreakwireHal`） | 0x1480 |
| nvFlags | Components.NvFlags（RamNvStore） | 0x6100 |
| gnssDriver | Components.GnssDriver（暫沿用 TEL0157，型號 TBD） | 0x5000 |
| usMpu6050 | Components.UsMpu6050Sim（真機換 UsMpu6050 0x4200） | 0x4280 |
| usDht22 | Components.UsDht22Sim（真機換 UsDht22 0x4300） | 0x4380 |
| sdLogger | Components.SdLoggerSim（真機換 SdLogger 0x2000；CARD_ROLE=US_LOG） | 0x2080 |
| chuteServoDriverSim | Components.ChuteServoDriverSim（真機換 ChuteServoDriver 0x3200） | 0x3280 |
| tlmSend | Components.TlmSend（`TlmSource::US`，停用 CorePack） | 0x8000 |
| framer | Components.Framer | 0x8100 |
| comQueue | Components.ComQueue | 0x8200 |
| linkDriver | Components.WifiDriverSim（CMake `LINK_PHY=WIFI` 產生，見 `link_driver_instance.fpp.in`） | 0x8980 |

連線：
- 上級開傘：`flightMode.chuteCmdOut` → `chuteServoDriverSim.cmdIn`。
- 上級分離：`usBreakwire.discreteOut` → `flightMode.discreteIn`（上級分離斷線偵測 GPIO21，外部 10 kΩ 上拉到 3.3 V、環路接 GND，連著 LOW／斷開 HIGH；由 `flightMode` FPP 參數 `usBreakwireGpio=21` 設定，ESP32 讀硬體、SIL 用預設連著的 `SimBreakwireHal`）；`usMpu6050.mpuOut[1]` → `flightMode.mpuIn`（上級分離加速度尖峰確認與離台偵測）。
- 紀錄：`usMpu6050.mpuOut[0]` → `sdLogger.mpu6050In`；`usDht22.humTempOut` → `sdLogger.humTempIn`。
- GNSS：`gnssDriver.fixOut[0]` → `tlmSend.gnssIn`；`gnssDriver.fixOut[1]` → `sdLogger.gnssIn`。
- 無線下行（`WirelessDownlink`）：`tlmSend.pktOut[0..3]` → `comQueue.comIn[1..4]` → `comQueue.buffOut` → `framer.comIn` → `framer.framedOut` → `linkDriver.dataIn`；`linkDriver.comStatusOut` → `comQueue.comStatusIn`。
- SIL 開機在 `loadParameters()` 之後自動 `sdLogger.startLogging(US_LOG)`（飛行紀錄器，不靠 GDS 下 START）。

## 發射台上自檢（FM-18c）
上級在尚未離台時自檢 MPU6050 與斷線：MPU 缺資料／過期／非有限／靜置不合理連續滿 `t_us_mpu_pad_fault_s`（1.00 s）→ 事件 `UsMpuNoGo`「上級 MPU 異常，禁止發射」；斷線去彈跳後為斷開連續滿 `t_us_bw_pad_fault_s`（1.00 s）→ 事件 `UsBreakwireNoGo`「上級斷線未接好，禁止發射」。恢復持續滿 1.00 s 分別發 `UsMpuGo`／`UsBreakwireGo`。沒有新增遙測頻道。UsMcu 沒有臍帶，不能自己擋發射；發射互鎖在發射架（PadMcu），需地面站或發射架看到這些事件後不發射。詳見 `Components/MCU/FlightMode/README.md`。

## 無線下行鏈（WiFi STA＋UDP）
比照 `DsMcu` 既有的 WiFi 下行架構（詳見 `Components/Wireless/WifiDriver/README.md`）：
- **節點設定（依 `docs/hardware/PINMAP.md` §6）**：STA 模式，預設固定靜態 IP `192.168.4.12`（`0xC0A8040C`）、子網路遮罩 `255.255.255.0`、閘道與地面 AP `192.168.4.1`（`0xC0A80401`）、本機與地面 UDP 埠 `4212`（由 `UsMcuTopology.cpp` 透過 `linkDriver.setNodeDefaults(...)` 設定；若 `UsMcuPrmDb.dat` 存有參數則以參數為準）。
- **承載與重連**：UDP 單資料報一幀（不阻塞重傳）；斷線由 `WifiReconnectLogic` 以指數退避（預設 500 ms → 5000 ms）非阻塞重連，控制迴圈不阻塞。
- **憑證**：SSID／密碼僅由 `IWifiCredStore` 載入（不支援無密碼 Open WiFi），不入庫、不進 FPP 參數與日誌；SIL 使用既有假值 `SimWifiCredStore`。
- **每部署遙測設定**：`tlmSend` 設為 `TlmSource::US`（幀來源 `0x02`），並預設停用 `DsMcu` 專用的 `CorePack`（`APID_RATE_DIV_CORE=0`，因 `UsMcu` 無估態／控制律／尾翼舵機）。
- **刻意不接的埠**：
  - `linkDriver.dataOut` 維持不接（本 PR 不含上行接收與 `UplinkAuth`）。
  - `comQueue.comIn[0]`（P0）比照 `DsMcu` 維持不接（Issue #87，須另行核准）。
- **GPS 頻道**：`gnssDriver.fixOut[0]` 已接 `tlmSend.gnssIn`（`RocketTypes.GnssData`），收到定位後送出該定位的資料。Linux SIL 使用真驅動 `gnssDriver`，沒有部署 `gnssDriverSim`，預設不會自行產生 GNSS 定位；尚未收到定位前，GPS 頻道仍以同尺寸全 0 佔位版面送出。

## 頻寬預算（依程式實作計算）
`FramerCore` 每幀固定開銷為標頭 **26 B**（`FRAMER_HEADER_BYTES`）＋ CRC-32 **4 B**（`FRAMER_TRAILER_CRC`）＝ **30 B**。

### UsMcu 下行頻道（預設設定）
| 頻道 | APID | 優先層 | 酬載 | 空中幀（含 26 B 標頭＋4 B CRC） | 預設速率（`rg100Hz` 分頻） | 酬載資料量 | 空中資料量（UDP 酬載） |
|---|---|---|---:|---:|---|---:|---:|
| CorePack（DsMcu 專用） | `0x011` | P1 | 18 B | — | 停用（`rateDiv=0`） | 0 B/s | 0 B/s |
| GPS（`GpsPack`） | `0x012` | P1（tier1） | 16 B | 46 B | 1 Hz（`rateDiv=100`） | 16.0 B/s | 46.0 B/s |
| P1／P2 佔位 | `0x010`／`0x020` | P1／P2 | 4 B | — | 停用（`rateDiv=0`） | 0 B/s | 0 B/s |
| P3 診斷 | `0x030` | P3（tier2） | 4 B | 34 B | 1 Hz（`rateDiv=100`） | 4.0 B/s | 34.0 B/s |
| P4 可犧牲 | `0x040` | P4（tier2） | 4 B | 34 B | 0.5 Hz（`rateDiv=200`） | 2.0 B/s | 17.0 B/s |
| **UsMcu 合計** | — | — | — | **2.5 幀/s** | — | **22.0 B/s** | **97.0 B/s（0.78 kbps）** |

計入 IPv4（20 B）＋ UDP（8 B）＝每幀 +28 B 時，`UsMcu` IP 層總流量為 **167.0 B/s（1.34 kbps）**。

### 四節點合計對比保守 WiFi UDP 預算
| 節點 | 靜態 IP：埠 | 幀率 | 空中資料量（UDP 酬載） | IP＋UDP 層估算 | 備註 |
|---|---|---:|---:|---:|---|
| `DsMcu` | `192.168.4.11:4211` | 7.5 幀/s | 337.0 B/s（2.70 kbps） | 547.0 B/s（4.38 kbps） | CorePack 5 Hz（48 B）＋GPS 1 Hz（46 B）＋P3 1 Hz（34 B）＋P4 0.5 Hz（34 B）；由 `TlmSend` 程式推算 |
| `UsMcu` | `192.168.4.12:4212` | 2.5 幀/s | 97.0 B/s（0.78 kbps） | 167.0 B/s（1.34 kbps） | 本 PR 實作 |
| `DsCam` | `192.168.4.13:4213` | TBD | TBD（尚未接 WiFi） | TBD | 影像分塊大小與幀率由相機組定案 |
| `UsCam` | `192.168.4.14:4214` | TBD | TBD（尚未接 WiFi） | TBD | 影像分塊大小與幀率由相機組定案 |
| **DsMcu＋UsMcu 遙測合計** | — | **10.0 幀/s** | **434.0 B/s（3.47 kbps）** | **714.0 B/s（5.71 kbps）** | 佔 1 Mbps 保守預算（125,000 B/s，*假設值*）約 **0.35%**（IP 層 **0.57%**），餘裕 >99% 留給雙相機串流 |

> **ComQueue 份額單位說明**：`ComQueue` 的兩層保留時槽（預設 tier1:tier2＝`4:1`）與 tier1 內份額（預設 P0:P1:P2＝`1:3:1`）單位皆為**「幀數（frames）」，不是位元組數（bytes）或空中時間**。目前 `UsMcu` 有效幀長度相近（34–46 B），幀數比大致等同資料量比；若未來加入大尺寸影像／分塊幀，需再依實際位元組或發射時間重估。

## GNSS 整合與其他 PR 對齊（#98、#109、#101）
- **PR #98（GNSS，`Gnss/esp32s3-pinmap`）**：`rg100Hz.RateGroupMemberOut[2]` 已接 `gnssDriver.schedIn`，無線下行接在 `[3..5]`，確保同拍先更新 GNSS 再由 `tlmSend.run` 取樣；`GnssChain` 已接 `gnssDriver.fixOut[0] -> tlmSend.gnssIn` 與 `gnssDriver.fixOut[1] -> sdLogger.gnssIn`。
- **PR #109（斷線分離，`MCU/us-breakwire-separation`）**（已合入本分支）：`rg1kHz` 最前面先執行 `usBreakwire`；無線下行（PR #111）不碰 `rg1kHz`、`UsChain`、`UsRecord` 與 `FlightMode`；Base ID `0x8000–0x8200`、`0x8980` 與 `usBreakwire`（`0x1480`）完全不重疊。
- **PR #101（移除 LoRa，`Wireless/remove-lora`，已合入 main）**：`UsMcu` 的 `linkDriver` 是 `WifiDriverSim`，與 `DsMcu` 一樣使用 #101 拆出的共用 `LinkDriverCore`。`UsMcu/Top/CMakeLists.txt` 不引用已移除的 `RfDriverSim`，`LINK_PHY=LORA` 直接報錯擋下（LoRa 已全面棄用）。

## SIL 實跑結果（3 s）

以下為加入 GNSS 之前的既有紀錄。
```
SdLoggerSim READY
FlightMode 中止指令來源 PIL 接（FM-04）
Platform 開機 reset=POWER_ON (1)
WifiDriverSim OFF (0) -> INIT (1)
WifiDriverSim INIT (1) -> SELFTEST (2)
UsDht22Sim OFF (0) -> INIT (1)
UsDht22Sim INIT (1) -> SELFTEST (2)
WifiDriverSim link up
WifiDriverSim SELFTEST (2) -> READY (3)
UsMpu6050Sim READY
UsMcu linkDriver staticIp=192.168.4.12 port=4212->4212 linkUp=1 sentFrames=8 txDropped=0 tlmSend pktsSent=8
UsMcu sdLogger writeCount=51 dropCount=0 sdBusyCount=0 mediaBytes=2632
```
`rg100Hz` 沒有 `RateGroupCycleSlip`／沒有因 SD 寫入或 WiFi 下行造成的逾時；`txDropped=0`。3 秒內發出 8 幀（GPS 3 幀＋P3 3 幀＋P4 2 幀＝8 幀，驗證 `CorePack` 已停用且全鏈暢通）。本機上看過 `Platform` 的 1 kHz `LoopOverrun` 與偶發 `rg1kHz` `RateGroupCycleSlip`（既有主機時序，DsMcu 也有）。

SIL 預設 MPU 讀值是靜置（accel Z＝2048 LSB＝1 g、gyro＝0），但 `MpuSimDevice` 現在預設會疊加決定性的微小 LSB 雜訊，所以靜置時會維持 `UsMpu6050Sim READY`，不會再出現 `FAULT reason=3`（2027-01-01 stuck 修正；上面 3 s 紀錄是修正前的舊輸出）。要模擬卡死請呼叫 `MpuSimDevice::setFrozen(true)`；要回到舊的完全固定輸出請呼叫 `setNoise(false)`，這兩種情況約 0.51 s 後會進 `FAULT_STUCK`。要用飛行剖面請呼叫 `MpuSimDevice::setTruth`／`UsMpu6050Sim::setTruth` 餵變化中的原始值。`UsMpu6050Sim` 只把 `valid` 樣本送到 `mpuOut`，避免自測／FAULT 期間刷 `SeqGap`。

## 上級開傘（S2）

`chuteServoDriverSim`（0x3280）在 rg1kHz member 2 排程（`usBreakwire` → `flightMode` 之後、`platform` 之前），`flightMode.chuteCmdOut → chuteServoDriverSim.cmdIn`。FlightMode 的上級開傘計時（FM-18）到了送出 `ChuteCmd(stage=US)`，驅動在 READY 時把 SG90 從 `closed_us`（預設 1500）開到 `open_us`（預設 2000，+90°），之後保持開著，只開一次。細節見 `Components/Servo/ChuteServoDriver/README.md`。

## 還沒接的
| 要接的 | 卡在 |
|---|---|
| `comQueue.comIn[0]`（P0 事件來源） | Issue #87，須另行核准 |
| `linkDriver.dataOut`（上行與 `UplinkAuth`） | 不在本 PR 範圍 |
| 上級開傘 `chuteServoDriver`（真機 0x3200） | SIL 目前接的是 Sim 版 `chuteServoDriverSim`（0x3280）；真機部署要換成 `ChuteServoDriver` 並在初始化時 `configure(GPIO4, LEDC ch 0, timer 0)` |
| 上級雲台 | 已取消（PINMAP §1），S2 移除 |
| 相機不併入本部署（見 `Deployments/UsCam`） | — |
| GNSS 實機部署 | 已有 ESP32-S3 UART1 程式，尚未實機驗證；MCU 的 ESP32 平台部署尚未完成 |

## GNSS（ESP32-S3）

依 `docs/hardware/PINMAP.md`：UART1，GPIO17 為 MCU TX → GNSS RX，GPIO18 為 MCU RX ← GNSS TX；9600、8N1，無流量控制。
`gnssDriver`（`0x5000`，與 DsMcu 相同；兩個部署各自有獨立的 ID 空間）掛在 `rg100Hz.RateGroupMemberOut[2]`。
- **`fixOut[0]`（遙測）：`tlmSend.gnssIn`**，經 WiFi 下行（UsMcu `192.168.4.12:4212`）送到地面。
- **`fixOut[1]`（紀錄）：`sdLogger.gnssIn`**，接既有的 `SdLoggerSim`。`gnssDriver` 排在 `sdLogger` 之後，所以 `sdLogger` 於下一拍寫入收到的定位。
- 沒有接任何估態或控制元件。

型號暫沿用 TEL0157，最終型號 TBD。Linux SIL 使用真驅動，不會自行產生 GNSS 定位，未注入資料時 `SELFTEST_TIMEOUT_S` 到時 GNSS 會進入 `FAULT`，不影響其他元件。
詳見 [`Components/Gnss/GnssDriver/README.md`](../../Components/Gnss/GnssDriver/README.md)。

## 上級斷線互鎖（`usBreakwire`，Base ID `0x1480`）
- 已接 `flightMode.usNoGoOut -> usBreakwire.noGoIn`；架上 GO 時輸出 50 ms／50 ms 開汲極方波，NO-GO 時釋放並讓 DsMcu 撤掉 `RocketStatus.ready`（DsMcu 已有 `UmbilicalLink` 外殼，但須待 `dsBreakwire.usGoOut → umbilicalLink.usGoIn` 接上才生效）。Phase 1 依下級每 50 ms 的 5 ms 在線脈衝判斷連著；連續 300 ms 沒收到脈衝就回報斷開，交給退回做法。上電順序：**先開下級電源，再開上級**，否則上級會判定斷開而在架上開傘。Base ID `0x1480` 與 DsMcu 的 `dsBreakwire` 相同，F´ Base ID 每個部署各自一份，不衝突。詳見 `Components/MCU/FlightMode/README.md`。
