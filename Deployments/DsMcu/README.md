# DsMcuDeployment

DS 飛控 MCU（獨立板），含控制律。**本版是 Linux SIL**（F´ v4.4.1）；ESP32 版下一個 PR，連線圖相同、只換時鐘與 HAL。

## 怎麼建、怎麼跑
```bash
git submodule update --init lib/fprime          # F´ v4.4.1
pip install fprime-tools==4.4.0 fprime-fpp==3.4.0
tools/sil/build_mcu_sil.sh --run 3              # 建 DsMcu＋UsMcu，各跑 3 秒印事件
```
> 為什麼不在根目錄 `cmake`：F´ v4 configure 時會對整個專案跑 `fpp-depend`，目前其他組有 fpp 錯誤，根專案 configure 不起來（見 issue）。修好後根目錄就能直接建。

連 GDS：`Deployments_DsMcu -a 127.0.0.1 -p 50000`（先開 `fprime-gds`）。

## 速率群組（基準時鐘 1 ms）
| 群組 | 成員（依序） |
|---|---|
| **rg1kHz** | `silImuFeed` → `estimator` → `flightMode` → `controller` → `actuatorMgr` → `dsBreakwire` → `platform`（最後，踢狗） |
| rg100Hz（Core 0） | `baroDriverSim` → `tlmSend` → `comQueue` → `linkDriver`（預設 `WifiDriverSim`，無線下行鏈）→ `gnssDriver` → `umbilicalLink`（#37-3，內部節流至 10 Hz） |
| rg1Hz | `CdhCore.tlmSend`、`FileHandling.fileDownlink`、systemResources、`ComCcsds.comQueue`、`ComCcsds.aggregator`、`CdhCore.cmdDisp`、`CdhCore.health`、`ComCcsds.commsBufferManager`（這裡的 comQueue 是 F´ ComCcsds 子拓樸的實例，不是 rg100Hz 無線下行鏈的 `comQueue`；tlmSend 同理是 CdhCore 的） |

1 kHz 的順序就是資料流：IMU 先出樣本 → 估態 → 模式（用這拍的估態）→ 控制（用這拍的模式）→ 作動 → 踢狗。

## 資料流
```
silImuFeed ─ImuData──►┐
baroDriverSim ─Baro──►│ estimator ─State[0]─► controller ─FinCmd─► actuatorMgr ─ServoCmd─► （待接 servoDriver）
                      │           ─State[1]─► flightMode ─Mode[0]─► estimator
                      │                                  ─Mode[1]─► controller
                      │                                  ─SepCmd──► actuatorMgr ─SepCmd──► （待接 sepServoDriver）
                      │                                  ─閂鎖／phase─► nvFlags（RAM 後端）

無線下行鏈（rg100Hz／Core 0，全部 passive，Issue #60）：
tlmSend ─pktOut[0..3]（P1..P4）─► comQueue.comIn[1..4] ─buffOut─► framer ─framedOut─► linkDriver.dataIn
                                       ▲                                                   │
                                       └──────────── comStatusOut（忙碌／就緒）─────────────┘
```

無線鏈說明：
- tlmSend → comQueue → framer 之間傳的是 LogicalPacket（`Components/Wireless/Ports/LogicalPacket.hpp`，板內格式），framer 才組成 §2 空中幀。
- `linkDriver` 收下一幀就回報忙碌，`LinkDriverCore` 送完才回報就緒；comQueue 忙碌時不吐幀，每拍最多 `maxPktsPerRun` 幀。
- 鏈路驅動由 CMake `LINK_PHY` 選擇（預設 `WIFI`，SIL 用 `WifiDriverSim` 0x8980，真機為 `WifiDriver` 0x8900）。原 LoRa 驅動（`RfDriver` 0x8400／`RfDriverSim` 0x8480）與 `LINK_PHY=LORA` 已全面移除；`LINK_PHY=BLE` 因 `BleDriverSim` 尚無 F´ 外殼，目前建置階段明確報錯。
- tlmSend 的頻道輸入（tlmIn）還沒有：目前各 APID 送 4 B 佔位酬載（tlmSend 拍數），只為讓鏈路在 SIL 有幀在跑。

## 實例與 Base ID
| 實例 | 元件 | Base ID |
|---|---|---|
| rg1kHz／rg100Hz／rg1Hz | Svc.ActiveRateGroup | 0x0100／0x0200／0x0300 |
| rateGroupDriver、chronoTime、timer、systemResources、comDriver | Svc／Drv | 0x0400–0x0800 |
| platform | Mcu.Platform | 0x1000 |
| silImuFeed | Mcu.SilImuFeed（SIL 佔位） | 0x1080 |
| estimator | Mcu.Estimator | 0x1100 |
| controller | Mcu.Controller | 0x1200 |
| actuatorMgr | Mcu.ActuatorMgr | 0x1300 |
| flightMode | Mcu.FlightMode（role DS） | 0x1400 |
| baroDriverSim | Components.BaroDriverSim | 0x4180 |
| nvFlags | Components.NvFlags（RamNvStore） | 0x6100 |
| gnssDriver | Components.GnssDriver（暫沿用 TEL0157，型號 TBD） | 0x5000 |
| tlmSend | Components.TlmSend | 0x8000 |
| framer | Components.Framer | 0x8100 |
| comQueue | Components.ComQueue | 0x8200 |
| linkDriver | Components.WifiDriverSim（預設 `LINK_PHY=WIFI`；真機 WifiDriver 0x8900） | 0x8980 |
| uplinkAuth | Components.UplinkAuth（RamAuthNvStore） | 0x8300 |
| umbilicalLink | Components.UmbilicalLink（#37-3 臍帶外殼） | 0x8500 |
| CdhCore／ComCcsds／FileHandling | F´ 子拓樸 | 0x01000000／0x02000000／0x05000000 |

## SIL 實跑結果（3 s）

以下為加入 GNSS 之前的既有紀錄。
```
BaroDriverSim OFF → INIT → SELFTEST → READY
FlightMode 中止指令來源 PIL 接（FM-04）            ← FM-20 已填（Issue #81，管線清空後重算）；SIL 是 POWER_ON，不走重啟恢復
ActuatorMgr 尾翼鎖中位 reason=CMD_LOCK        ← Controller 在非主動模式送 lockNeutral，正確
Platform 開機 reset=POWER_ON
Estimator 墊上對準完成 tilt_rad=0.000000       ← 約開機後 0.6 s（0.1 s IMU 自檢 + 0.5 s 對準）
```

## 還沒接的（等其他組模組能用真 F´ 編譯）
| 要接的 | 卡在 |
|---|---|
| `actuatorMgr.servoCmdOut → servoDriver(Sim)` | Servo 組模組找不到自己的標頭（issue） |
| `actuatorMgr.sepCmdOut → sepServoDriver(Sim)` | 同上 |
| `imuDriver(Sim) → estimator.imuIn`（取代 silImuFeed） | `EnvSensingBus.fpp` 沒進 CMake（issue） |
| `powerMonitor／UvState → actuatorMgr.uvIn、flightMode.uvIn` | PowerMonitor 指令 handler 簽名不合 v4.4.1（issue） |
| `flightMode.modeOut[5]` | `modeOut[2]` 已接 `uplinkAuth`、`modeOut[3]` 已接 `dsBreakwire.modeIn`、`modeOut[4]` 已接 `umbilicalLink`；`modeOut[5]` 待接 `sdLogger` |
| `dsBreakwire.usGoOut → umbilicalLink.usGoIn` | 外殼已實作 `usGoIn_handler` 並載入 `usGoMaxAge_s`，但此線尚未接上。接上時，外殼要把 `UmbilicalLinkParams` 的 `requireUsInterlock` 設成 `true`；目前維持預設 `false` |
| `umbilicalLink.padStatusOut → flightMode.padStatusIn` | 只留註解 TODO；接進 FlightMode 輸入，另開 PR，須 Edward 明確同意並本人合併。目前 `flightMode.padStatusIn` 未接，維持原本的預設值 |
| `umbilicalLink.uartOut／uartIn`、`umbilicalLink.bitIn` | 臍帶 UART2（GPIO47／48）依 PINMAP 預留延後處理；BIT 彙整來源尚未接線（`computeReady()` 恆為 `false`，fail-safe） |
| tlmSend 頻道輸入（tlmIn）、`comQueue.comIn[0]` ← P0 事件來源 | tlmSend 還沒有 tlmIn 埠；P0 事件來源（flightMode／uplinkAuth…）還沒有輸出埠 |
| 上行 `uplinkAuth` 中止回呼 → `flightMode` | `linkDriver.dataOut → uplinkAuth.dataIn` 已接線；`onAbort` 接進 `FlightMode` 待後續整合 |
| `sdLogger` | 紀錄組後續接入 |
| `gnssDriver.fixOut[0]`、`gnssDriver.fixOut[1]` | DsMcu 的 `tlmSend` 已有 `gnssIn` 埠，但 `gnssDriver.fixOut[0]`／`[1]` 在 DsMcu 都還沒接；接到遙測屬於 Issue #87 凍結範圍，要等 Edward 另外核准。DsMcu 尚無 `sdLogger` |
| GNSS 實機部署 | 已有 ESP32-S3 UART1 程式，尚未實機驗證；MCU 的 ESP32 平台部署尚未完成 |

## GNSS（ESP32-S3）

依 `docs/hardware/PINMAP.md`：UART1，GPIO17 為 MCU TX → GNSS RX，GPIO18 為 MCU RX ← GNSS TX；9600、8N1，無流量控制。
`gnssDriver`（`0x5000`）掛在 `rg100Hz.RateGroupMemberOut[4]`。
**`fixOut[0]`（遙測）未接線；`fixOut[1]`（紀錄）未接線。** 也沒有接 `estimator`。
型號暫沿用 TEL0157，最終型號 TBD。Issue #87 的 P0 與 `tlmIn` 未變更。
Linux SIL 不會自行產生 GNSS 定位，未注入資料時 `SELFTEST_TIMEOUT_S` 到時 GNSS 會進入 `FAULT`，不影響其他元件。
詳見 [`Components/Gnss/GnssDriver/README.md`](../../Components/Gnss/GnssDriver/README.md)。

## 下級斷線互鎖（`dsBreakwire`，Base ID `0x1480`）
- 接在 `rg1kHz.RateGroupMemberOut[5]`，位於 `actuatorMgr`（[4]）之後、`platform`（[6]）之前；`flightMode.modeOut[3] -> dsBreakwire.modeIn`，開機讀 FPP 參數 `dsBreakwireGpio`（預設 `21`）。
- 架上監看上級 GPIO21 10 Hz 開汲極方波（SIL 預設由 `SimDsBreakwireHal` 模擬健康方波，開機約 150 ms 內印出 `UsInterlockGo` 事件）；離台後持續拉低供上級分離斷線偵測。架上另每 50 ms 在線路 HIGH 時拉低 5 ms 發「在線脈衝」給上級，量測心跳時排除自己的脈衝。`UmbilicalLink` F´ 外殼已放進本拓樸，但 `dsBreakwire.usGoOut` 尚未接到 `umbilicalLink.usGoIn`（無線組 Viktor），接上之前點火聯鎖不生效。Base ID `0x1480` 與 UsMcu 的 `usBreakwire` 相同，F´ Base ID 每個部署各自一份，不衝突。上電順序：**先開下級電源，再開上級**。
- 飛行中異常重開：觀察到自身離台時經專用埠把 NvFlags 專用欄位 `dsLiftoffLatched` 設為 true（不讀寫 NvFlags `phase`）；開機時若是 WATCHDOG／BROWNOUT／PANIC 且有標記，直接持續拉低（Phase 2），不回到 Phase 1 發脈衝。正常上電或軟體重開會清除標記。本部署目前使用 `RamNvStore`，NvFlags 的 ESP32 NVS 後端尚未實測；RAM 儲存不跨程序保留，接上 NVS 後端並實測前，實機重開後無法保留此標記。詳見 `Components/MCU/FlightMode/README.md`。
