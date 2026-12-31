# UsMcuDeployment

US 飛控 MCU（獨立板）。**不含控制律**：不安裝 Controller、ActuatorMgr、ServoDriver（尾翼），也不負責級間分離（分離時機判斷、SEP_FAIL 與分離供電在 DS，見 gate A9）。

**本版是 Linux SIL**（F´ v4.4.1）。建置與執行：`tools/sil/build_mcu_sil.sh --run 3`（見 `Deployments/DsMcu/README.md`）。

## 速率群組（基準時鐘 1 ms）
| 群組 | 成員 |
|---|---|
| rg1kHz | `flightMode`（role US）→ `chuteServoDriverSim` → `platform`（最後，踢狗） |
| rg100Hz | `usMpu6050` → `sdLogger`（flush；寫入在 schedIn，輸入埠只進佇列、不擋 100 Hz）→ `gnssDriver` |
| rg1Hz | tlmSend、fileDownlink、systemResources、comQueue、aggregator、cmdDisp、health、commsBufferManager、`usDht22`（元件規範：偶數 tick 觸發、下一 tick 解碼，每 2 s 一筆；不可接 rg100Hz） |

## 實例與 Base ID
| 實例 | 元件 | Base ID |
|---|---|---|
| rg1kHz／rg100Hz／rg1Hz | Svc.ActiveRateGroup | 0x0100／0x0200／0x0300 |
| rateGroupDriver、chronoTime、timer、systemResources、comDriver | Svc／Drv | 0x0400–0x0800 |
| platform | Mcu.Platform | 0x1000 |
| flightMode | Mcu.FlightMode（`setDeploymentRole(US)`） | 0x1400 |
| nvFlags | Components.NvFlags（RamNvStore） | 0x6100 |
| gnssDriver | Components.GnssDriver（暫沿用 TEL0157，型號 TBD） | 0x5000 |
| usMpu6050 | Components.UsMpu6050Sim（真機換 UsMpu6050 0x4200） | 0x4280 |
| usDht22 | Components.UsDht22Sim（真機換 UsDht22 0x4300） | 0x4380 |
| sdLogger | Components.SdLoggerSim（真機換 SdLogger 0x2000；CARD_ROLE=US_LOG） | 0x2080 |

連線：`usMpu6050.mpuOut` → `sdLogger.mpu6050In`；`usDht22.humTempOut` → `sdLogger.humTempIn`。
SIL 開機在 `loadParameters()` 之後自動 `sdLogger.startLogging(US_LOG)`（飛行紀錄器，不靠 GDS 下 START）。

## SIL 實跑結果（3 s）

以下為加入 GNSS 之前的既有紀錄。
```
SdLoggerSim READY
FlightMode 中止指令來源 PIL 接（FM-04）            ← FM-20 已填（Issue #81，管線清空後重算）；SIL 是 POWER_ON，不走重啟恢復
Platform 開機 reset=POWER_ON
UsDht22Sim OFF -> INIT -> SELFTEST
UsMpu6050Sim READY
UsMcu sdLogger writeCount=51 dropCount=0 sdBusyCount=0 mediaBytes=2632
```
`rg100Hz` 沒有 `RateGroupCycleSlip`／沒有因 SD 寫入造成的逾時；`QueueFullDrop`＝0。本機上看過 `Platform` 的 1 kHz `LoopOverrun` 與偶發 `rg1kHz` `RateGroupCycleSlip`（既有主機時序，DsMcu 也有）。

SIL 預設 MPU 讀值是靜置（accel Z＝2048 LSB＝1 g、gyro＝0），但 `MpuSimDevice` 現在預設會疊加決定性的微小 LSB 雜訊，所以靜置時會維持 `UsMpu6050Sim READY`，不會再出現 `FAULT reason=3`（2027-01-01 stuck 修正；上面 3 s 紀錄是修正前的舊輸出）。要模擬卡死請呼叫 `MpuSimDevice::setFrozen(true)`；要回到舊的完全固定輸出請呼叫 `setNoise(false)`，這兩種情況約 0.51 s 後會進 `FAULT_STUCK`。要用飛行剖面請呼叫 `MpuSimDevice::setTruth`／`UsMpu6050Sim::setTruth` 餵變化中的原始值。`UsMpu6050Sim` 只把 `valid` 樣本送到 `mpuOut`，避免自測／FAULT 期間刷 `SeqGap`。

## 上級開傘（S2）

`chuteServoDriverSim`（0x3280）在 rg1kHz member 1 排程，`flightMode.chuteCmdOut → chuteServoDriverSim.cmdIn`。FlightMode 的上級開傘計時（FM-18）到了送出 `ChuteCmd(stage=US)`，驅動在 READY 時把 SG90 從 `closed_us`（預設 1500）開到 `open_us`（預設 2000，+90°），之後保持開著，只開一次。細節見 `Components/Servo/ChuteServoDriver/README.md`。

## 還沒接的
| 要接的 | 卡在 |
|---|---|
| 上級開傘 `chuteServoDriver`（真機 0x3200） | SIL 目前接的是 Sim 版 `chuteServoDriverSim`（0x3280）；真機部署要換成 `ChuteServoDriver` 並在初始化時 `configure(GPIO4, LEDC ch 0, timer 0)` |
| 上級雲台 | 已取消（PINMAP §1），S2 移除 |
| 相機不併入本部署（見 `Deployments/UsCam`） | — |
| `gnssDriver.fixOut[0]` → 遙測 | 未接線；上級下行鏈定案走 WiFi（UsMcu `192.168.4.12:4212`），LoRa 全面棄用。UsMcu 目前還沒有接遙測送出（沒有自訂 `tlmSend`，也沒有接 WiFi 下行），所以 `fixOut[0]` 仍然沒有接線；之後由無線組另開 PR 接上 |
| GNSS 實機部署 | 已有 ESP32-S3 UART1 程式，尚未實機驗證；MCU 的 ESP32 平台部署尚未完成 |

## GNSS（ESP32-S3）

依 `docs/hardware/PINMAP.md`：UART1，GPIO17 為 MCU TX → GNSS RX，GPIO18 為 MCU RX ← GNSS TX；9600、8N1，無流量控制。
`gnssDriver`（`0x5000`，與 DsMcu 相同；兩個部署各自有獨立的 ID 空間）掛在 `rg100Hz.RateGroupMemberOut[2]`。
- **`fixOut[0]`（遙測）：未接線。**
- **`fixOut[1]`（紀錄）：`sdLogger.gnssIn`**，接既有的 `SdLoggerSim`。`gnssDriver` 排在 `sdLogger` 之後，所以 `sdLogger` 於下一拍寫入收到的定位。
- 沒有接任何估態或控制元件。

型號暫沿用 TEL0157，最終型號 TBD。Linux SIL 不會自行產生 GNSS 定位，未注入資料時 `SELFTEST_TIMEOUT_S` 到時 GNSS 會進入 `FAULT`，不影響其他元件。
詳見 [`Components/Gnss/GnssDriver/README.md`](../../Components/Gnss/GnssDriver/README.md)。
