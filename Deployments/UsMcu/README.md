# UsMcuDeployment

US 飛控 MCU（獨立板）。**不含控制律**：不安裝 Controller、ActuatorMgr、ServoDriver（尾翼），也不負責級間分離（分離時機判斷、SEP_FAIL 與分離供電在 DS，見 gate A9）。

**本版是 Linux SIL**（F´ v4.4.1）。建置與執行：`tools/sil/build_mcu_sil.sh --run 3`（見 `Deployments/DsMcu/README.md`）。

## 速率群組（基準時鐘 1 ms）
| 群組 | 成員 |
|---|---|
| rg1kHz | `usBreakwire`（GPIO21 斷線讀取）→ `flightMode`（role US）→ `chuteServoDriverSim`（上級開傘 SG90）→ `platform`（最後，踢狗） |
| rg100Hz | `usMpu6050` → `sdLogger`（flush；寫入在 schedIn，輸入埠只進佇列、不擋 100 Hz） |
| rg1Hz | tlmSend、fileDownlink、systemResources、comQueue、aggregator、cmdDisp、health、commsBufferManager、`usDht22`（元件規範：偶數 tick 觸發、下一 tick 解碼，每 2 s 一筆；不可接 rg100Hz） |

## 實例與 Base ID
| 實例 | 元件 | Base ID |
|---|---|---|
| rg1kHz／rg100Hz／rg1Hz | Svc.ActiveRateGroup | 0x0100／0x0200／0x0300 |
| rateGroupDriver、chronoTime、timer、systemResources、comDriver | Svc／Drv | 0x0400–0x0800 |
| platform | Mcu.Platform | 0x1000 |
| flightMode | Mcu.FlightMode（`setDeploymentRole(US)`） | 0x1400 |
| usBreakwire | Mcu.BreakwireDriver（讀 `flightMode.usBreakwireGpio()`，預設 GPIO21；SIL 用 `SimBreakwireHal`） | 0x1480 |
| nvFlags | Components.NvFlags（RamNvStore） | 0x6100 |
| usMpu6050 | Components.UsMpu6050Sim（真機換 UsMpu6050 0x4200） | 0x4280 |
| usDht22 | Components.UsDht22Sim（真機換 UsDht22 0x4300） | 0x4380 |
| sdLogger | Components.SdLoggerSim（真機換 SdLogger 0x2000；CARD_ROLE=US_LOG） | 0x2080 |

連線：`usBreakwire.discreteOut` → `flightMode.discreteIn`（上級分離斷線偵測 GPIO21，外部 10 kΩ 上拉到 3.3 V、環路接 GND，連著 LOW／斷開 HIGH；由 `flightMode` FPP 參數 `usBreakwireGpio=21` 設定，ESP32 讀硬體、SIL 用預設連著的 `SimBreakwireHal`）；`usMpu6050.mpuOut[0]` → `sdLogger.mpu6050In`；`usMpu6050.mpuOut[1]` → `flightMode.mpuIn`（上級分離加速度尖峰確認與離台偵測）；`usDht22.humTempOut` → `sdLogger.humTempIn`。

## 發射台上自檢（FM-18c）
上級在尚未離台時自檢 MPU6050 與斷線：MPU 缺資料／過期／非有限／靜置不合理連續滿 `t_us_mpu_pad_fault_s`（1.00 s）→ 事件 `UsMpuNoGo`「上級 MPU 異常，禁止發射」；斷線去彈跳後為斷開連續滿 `t_us_bw_pad_fault_s`（1.00 s）→ 事件 `UsBreakwireNoGo`「上級斷線未接好，禁止發射」。恢復持續滿 1.00 s 分別發 `UsMpuGo`／`UsBreakwireGo`。沒有新增遙測頻道。UsMcu 沒有臍帶，不能自己擋發射；發射互鎖在發射架（PadMcu），需地面站或發射架看到這些事件後不發射。詳見 `Components/MCU/FlightMode/README.md`。
SIL 開機在 `loadParameters()` 之後自動 `sdLogger.startLogging(US_LOG)`（飛行紀錄器，不靠 GDS 下 START）。

## SIL 實跑結果（3 s）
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

`chuteServoDriverSim`（0x3280）在 rg1kHz member 2 排程（`usBreakwire` → `flightMode` 之後、`platform` 之前），`flightMode.chuteCmdOut → chuteServoDriverSim.cmdIn`。FlightMode 的上級開傘計時（FM-18）到了送出 `ChuteCmd(stage=US)`，驅動在 READY 時把 SG90 從 `closed_us`（預設 1500）開到 `open_us`（預設 2000，+90°），之後保持開著，只開一次。細節見 `Components/Servo/ChuteServoDriver/README.md`。

## 還沒接的
| 要接的 | 卡在 |
|---|---|
| 上級開傘 `chuteServoDriver`（真機 0x3200） | SIL 目前接的是 Sim 版 `chuteServoDriverSim`（0x3280）；真機部署要換成 `ChuteServoDriver` 並在初始化時 `configure(GPIO4, LEDC ch 0, timer 0)` |
| 上級雲台 | 已取消（PINMAP §1），S2 移除 |
| 相機不併入本部署（見 `Deployments/UsCam`） | — |

## 上級斷線互鎖（`usBreakwire`，Base ID `0x1480`）
- 已接 `flightMode.usNoGoOut -> usBreakwire.noGoIn`；架上 GO 時輸出 50 ms／50 ms 開汲極方波，NO-GO 時釋放並讓 DsMcu 撤掉 `RocketStatus.ready`（須待 `UmbilicalLink` 外殼與接線完成才生效）。Phase 1 依下級每 50 ms 的 5 ms 在線脈衝判斷連著；連續 300 ms 沒收到脈衝就回報斷開，交給退回做法。上電順序：**先開下級電源，再開上級**，否則上級會判定斷開而在架上開傘。Base ID `0x1480` 與 DsMcu 的 `dsBreakwire` 相同，F´ Base ID 每個部署各自一份，不衝突。詳見 `Components/MCU/FlightMode/README.md`。
