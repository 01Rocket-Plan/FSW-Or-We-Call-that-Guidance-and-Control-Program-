# DsCam（上下級共用相機驅動；XIAO ESP32S3）

- 負責：相機組（Arthur）
- 硬體（`docs/hardware/PINMAP.md`，2026-12-30 定案）：**上下級相機都是 XIAO ESP32S3**，影像感測器是 XIAO ESP32S3 Sense 相機。
  下級 DsCam 原本是 ESP32-CAM 模組（內建 OV2640），上級 UsCam 原本是 OV7670；兩者都改成 XIAO ESP32S3。
- 本目錄原本只給下級用，現在是**上下級共用**的驅動：`Esp32CamCore` + `Esp32CamSimDevice` + F´ 外殼 `Esp32Cam`／`Esp32CamSim`。
  目錄名與元件名 `Esp32Cam` 沿用舊名，沒有改名。
- 型號 `XIAO_ESP32S3`（`CamModel` 新增，值 2；舊值 `OV7670`＝0、`ESP32_CAM`＝1 保留不重編）。
- 角色：`Esp32Cam` 由參數 `ROLE` 選 `DS_CAM`（預設）或 `US_CAM`；`Esp32CamSim` 由部署在啟動前呼叫 `configureIdentity(model, role)` 設定
  （DsCam 部署用預設 `DS_CAM`；UsCam 部署設 `US_CAM`）。自檢時模擬器件回報的 model／role 要和核心設定一致，否則 `TYPE_ROLE_MISMATCH`。
- 共用型別：`Components/Camera/CamTypes`（FPP 自動碼；不准手寫同名 C++ 型別，issue #36）
- 飛控連線：I2C → `ICamLink`；時脈預設 400 kHz。CamLink I2C 腳位與位址已定案（C2，#104，依 `docs/hardware/PINMAP.md`）如下，皆為**規格書／公開腳位表選定值，未經硬體實測**（實測待 HIL）：
  - 相機側（XIAO ESP32S3 Sense，上下級相同）：SDA＝D4＝GPIO5，SCL＝D5＝GPIO6（`ICamLink.hpp` 的 `kXiaoPinSda`／`kXiaoPinScl`，也是 `CamI2cConfig` 的預設）。選這兩腳是因為 Seeed 腳位表把它們列為預設 I2C 腳，而且不在 Sense 相機（GPIO10～18、38、39、40、47、48）、SD 卡槽（GPIO21、7、8、9）、麥克風（GPIO41、42）佔用的腳內，也不是 strapping／USB／UART0 腳。
  - 飛控側（DsMcu／UsMcu）：SDA＝GPIO8，SCL＝GPIO9（kFcPinSda／kFcPinScl），保留供之後飛控側使用。Esp32Cam 實際部署在相機板 Deployments/DsCam 與 Deployments/UsCam（SIL 用 Esp32CamSim，真機換 Esp32Cam），所以參數 I2C_PIN_SDA／I2C_PIN_SCL 的預設是相機側 5／6；XIAO 的 GPIO8／9 是 microSD SPI。這兩個參數目前只被記錄、沒有接到實體 I2C 驅動。
  - 7-bit 位址：`0x2A`（相機為從機；`kAddr7`，參數 `I2C_ADDR` 預設也改為 `0x2A`）。上下級相機各自接在該級 MCU 的 I2C0 上，是兩條分開的匯流排，所以兩台同址。`0x2A` 避開同匯流排的 ICM-20948 0x69、BME680 0x77、MPU6050 0x68，以及 NXP UM10204 Table 4 的保留位址 0x00～0x07、0x78～0x7F。
  - 新增單元測試 `test/CamLinkI2cPinsTest.cpp` 檢查上述常數。原本的 placeholder 常數 `kPinSdaPlaceholder`／`kPinSclPlaceholder` 與 `Esp32Cam_I2C_*_PLACEHOLDER` 已移除。
  - 本次不改 CamLink 幀格式、APID、拓樸與 MCU 交握邏輯；`Esp32Cam` 仍以 Drv.I2c（主機寫入）方式送出，XIAO 作為 I2C 從機的實體驅動尚未實作。 Esp32Cam.fpp 首行仍保留舊稱「飛控側驅動」。CamLink 的 I2C 上拉電阻待定。
- 儲存定案（首席 2026-12-31）：上下級相機板各自把 JPEG 錄到自己板上的 microSD；相機部署裡的 sdLogger（SdLoggerSim）保留，代表相機板本機 SD。CamLink 只傳小型中繼資料（指令、狀態、幀數）或縮圖，不傳完整影像。
- 完整錄影：相機板本機 SD（`ILocalSdStore`），上下級都是 **640×480 JPEG**；預覽：`IGroundPreviewLink`（不經 ICamLink／遙測）
- 影像埠：`Components.CamImageOut`（上下級共用，issue #32）：2KB `Fw.Buffer` 分塊，`frameNumber`/`chunkIndex`/`CamChunkFlag`；`FRAME_MAX_BYTES` 截斷不計 `photoCount`、維持 READY
- **編號（issue #75，SIL 測試發現）**：本機錄影通知與影像埠照片分開計數。
  - `imageOut.frameNumber`＝照片編號，從 1 連續加一；缺號才代表照片沒送到，或被截斷而未計入。
  - `CamStatus.frameCount`＝本機錄影通知次數（`recFrameCount`；ICamLink `FRAME_NOTIFY`，sim 約 20 次／秒）。
  - 每張成功送出的照片會記下當時的 `recFrameRef`，並發事件 `PhotoEmitted(photoNumber, recFrameRef)`。不改 `CamImageOut` 埠型別、不改 `CamStatus` 欄位、不改 ICamLink 幀通知格式。
- Rate groups：1 Hz／100 Hz；不碰 1 kHz；不 sleep、不讀系統時間做逾時、不動態配置

## 儲存設計（首席 2026-12-31 確認）

- 上下級的 XIAO ESP32S3 Sense 相機板，各自把 **640×480 JPEG** 錄到**自己板上的 microSD**。
- 完整影像**不經過 MCU**：I2C CamLink 頻寬太低；MCU 的 SPI2 SD 卡是給飛行紀錄用的。
- `CamImageOut`（`imageOut`）的用途是只把**縮圖或中繼資料**送到 MCU，不送完整影像。
- 現況（本次不改）：`CamImageOut` 埠型別與打包不變，也沒有做縮圖。目前的程式與接線和上面的用途不完全一致：
  - 兩個相機部署把 `imageOut` 接到**相機部署裡的** `sdLogger`（`SdLoggerSim`，代表相機板本機 SD），不是接到 MCU。
  - `Esp32CamCore::ingestCapturedFrame()` 會把呼叫端給的整幀資料切成 2 KB 分塊從 `imageOut` 送出，沒有縮小。
  - `Esp32Cam`／`Esp32CamSim` 外殼目前沒有呼叫 `ingestCapturedFrame()`，所以 `imageOut` 實際上不會送出資料。
  - 要把 `imageOut` 限定成只送縮圖或中繼資料，列為後續工作。

## 上級規格變更（因硬體更換）

上級相機從 OV7670 換成 XIAO ESP32S3 後，上級也改成和 DsCam 一樣，把 **640×480 JPEG** 錄到相機板本機 SD（首席 2026-12-31 決定）。
PR #55 的「上級 144p 灰階 1 fps」是 OV7670 沒有 JPEG 才定的，**隨 OV7670 一起停用**。這是硬體更換造成的規格變更。
舊 OV7670 驅動 `Components/Camera/Ov7670Driver` 已從 main 移除，保留在備用分支 `Camera/ov7670-spare`。
下傳預覽不在本次範圍，之後由無線組處理。

## FAULT 自動重試（K／R，自舊上級 OV7670 驅動移入）

- 來源：舊 `Components/Camera/Ov7670Driver/Ov7670Core.cpp` 的 `stepFault()`（備用分支 `Camera/ov7670-spare`）。
- 行為（與舊 OV7670 相同）：開啟時，在 FAULT 中每 **K** 個 1 Hz tick 自動重進 INIT 一次，並發事件 `RecoverAttempt(attempt, limit)`（ACTIVITY_HI），最多 **R** 次。
  第 R 次重試之後再過 K 個 tick 仍在 FAULT，就鎖在 FAULT，不再重試；只有 `RESET` 能清掉鎖定。自檢通過進入 READY 時，重試次數與鎖定歸零。
- 預設 K＝5、R＝3（舊 OV7670 的 `FAULT_RECOVER_K`／`FAULT_RECOVER_R` 預設值）。K＝0 當作 1。
- 參數（`Esp32Cam` 與 `Esp32CamSim` 都有）：
  - `FAULT_RECOVER`：0＝關、1＝開、其他值＝依角色（預設 2）。
  - `FAULT_RECOVER_K`（預設 5）、`FAULT_RECOVER_R`（預設 3）。
- **哪個角色開著**：預設 **US_CAM 開**、**DS_CAM 關**。
  - 上級 UsCam（US_CAM）：開，和舊 OV7670 驅動一樣會自動重試。
  - 下級 DsCam（DS_CAM）：關，維持原本行為，進 FAULT 後停在 FAULT，要 `RESET` 或 `STOP` 再 `POWER_ON`。
  - 用參數可以把任一個角色改成開或關。
- **重試時重新偵測感測器**：自動重試回到 INIT 時，會再讀一次 sensor PID（舊 OV7670 每次 INIT 都會重新讀晶片 ID）。
  - PID 認得（OV2640／OV3660）：照常往下走，偵測結果更新；成功時再發一次 `CamSensorDetected`。
  - PID 不認得：進 FAULT，`CamFault::ID_MISMATCH`，不會在沒有偵測到感測器的情況下進 READY。
- **`ID_MISMATCH` 不自動重試**：FAULT 的原因是 `ID_MISMATCH` 時，就算自動重試開著（US_CAM 預設），也不會重試，停在 FAULT，要 `RESET` 或 `STOP` 再 `POWER_ON`。`POWER_ON` 會重新偵測。
- UT：`test/XiaoCameraTest.cpp` 的 `XiaoRecover.*`。

## 指令

| 指令 | `Esp32Cam` | `Esp32CamSim` | 說明 |
|---|---|---|---|
| `POWER_ON` | ✓ | ✓ | 只在 OFF 接受；進入 INIT，並做一次感測器偵測 |
| `RESET` | ✓ | ✓ | 回 OFF，清 `frameCount`／`photoCount` 與 fault |
| `CAPTURE_START`／`CAPTURE_STOP` | ✓ | ✓ | 只在 READY 接受；只開關擷取，狀態留在 READY |
| `STOP` | ✓ | ✓ | 從舊 OV7670 驅動移入，上下級都有。任何狀態都回 OFF 並停止擷取；**不**清 `frameCount`／`photoCount`、**不**清 fault（和 RESET 不同）。之後要 `POWER_ON` 才能再啟動。一律回 OK |
| `SIM_INJECT` | — | ✓ | 注入模擬故障 |
| `SIM_SET_FRAME` | — | ✓ | 從舊 OV7670 Sim 移入。`enable=0` 時模擬器件不再推任何幀通知（自檢幀與錄影幀都不推），非 0 恢復 |

`SIM_INJECT` 的故障編號沿用 Esp32Cam 原本的定義（0 NONE、1 SILENT、2 NO_FRAMES、3 WRONG_MODEL、4 WRONG_ROLE），
和舊 OV7670 Sim 的編號不同。

## 開機感測器自動偵測

- 支援 OV2640 與 OV3660 兩種感測器，開機時依 sensor PID 判斷（首席 2026-12-31 決定）。
- PID 出處：espressif/esp32-camera v2.1.9（commit b3f7fe8）`driver/include/sensor.h`：`OV2640_PID = 0x26`、`OV3660_PID = 0x3660`。
  讀法見 `sensors/ov2640.c` `esp32_camera_ov2640_detect()`（bank 1 的 8-bit 暫存器 0x0A）與 `sensors/ov3660.c` `esp32_camera_ov3660_detect()`（16-bit 暫存器 0x300A／0x300B）。
- 時機：每次 `POWER_ON` 做一次（`Esp32CamCore::powerOn()`）；FAULT 自動重試回到 INIT 時也會再做一次（見上一節）。
- 成功：發一次事件 **`CamSensorDetected(sensor: CamSensor, sensorPid: U16)`**（ACTIVITY_HI）。`CamSensor`：`OV2640 = 0`、`OV3660 = 1`。
- 失敗（PID 不是上面兩個）：走既有 fault 路徑，`FaultRaised`，`CamFault::ID_MISMATCH`，detail＝讀到的 PID；沒有新增 fault 值。
- `CamStatus` 不變：沒有新增欄位，打包不變。
- PID 來源是 `ICamSensorProbe`。**Sim**（`Esp32CamSim`）接到 `Esp32CamSimDevice`，預設回報 OV2640 的 0x26，UT 可改成 OV3660 或其他值。
  **真機 `Esp32Cam` 目前沒有接 PID 來源**（repo 裡還沒有 XIAO 的 esp32-camera 韌體），所以真機外殼不會偵測、也不會發 `CamSensorDetected`。
- 640×480、`JPEG_QUALITY` 與時序沿用 OV2640 設定；OV3660 沒有另外調參數。

封包提案見 `../CamLinkPacket.md`。
- **驗證**：`tools/verify/fprime_verify.sh --ut Components/Camera/CamTypes Components/Camera/DsCam`；新行為的 UT 在 `test/XiaoCameraTest.cpp`

## 指令、事件、參數編號（相對 main `fad283e`）

編號取自 F´ v4.4.1 產生的拓樸字典；完整表格見 `Components/Recorder/TELEMETRY_EVENT_DICTIONARY.md` §H.1。
下面是相對編號（絕對 ID 減去元件 base id：DsCam `dsCam` 0x7080、UsCam `usCam` 0x7180）。

- **上級 UsCam**（main 上是 `Ov7670DriverSim`，C1 之後是 `Esp32CamSim`）：
  - 指令：`STOP` 2→4、`CAPTURE_START` 3→2、`CAPTURE_STOP` 4→3。`POWER_ON` 0、`RESET` 1、`SIM_INJECT` 5、`SIM_SET_FRAME` 6 不變。
  - 參數指令：`FRAME_MAX_BYTES_PRM_SET`／`_SAVE` 21／22→7／8、`FAULT_RECOVER_K_PRM_SET`／`_SAVE` 17／18→13／14、`FAULT_RECOVER_R_PRM_SET`／`_SAVE` 19／20→15／16。
    舊 OV7670 的 `BUS_TIMEOUT_MISSES`、`FRAME_TIMEOUT_TICKS`、`ENTRIES_PER_TICK`、`MODEL`、`ROLE`、`FRAME_PERIOD_TICKS` 參數指令不再存在；新增 `JPEG_QUALITY`（9／10）與 `FAULT_RECOVER`（11／12）的參數指令。
  - 事件：`RecoverAttempt` 2→3、`FrameTruncated` 3→2。新增 `CamSensorDetected` 4、`PhotoEmitted` 5。`StateChanged` 0、`FaultRaised` 1 不變。
  - 參數：`FRAME_MAX_BYTES` 7→0、`FAULT_RECOVER_K` 5→3、`FAULT_RECOVER_R` 6→4。新增 `JPEG_QUALITY` 1、`FAULT_RECOVER` 2。
- **下級 DsCam**（`Esp32CamSim`）：
  - 指令：`SIM_INJECT` 4→5。新增 `STOP` 4、`SIM_SET_FRAME` 6。`POWER_ON` 0、`RESET` 1、`CAPTURE_START` 2、`CAPTURE_STOP` 3 不變。
  - 參數指令：`FRAME_MAX_BYTES_PRM_SET`／`_SAVE` 5／6→7／8、`JPEG_QUALITY_PRM_SET`／`_SAVE` 7／8→9／10。新增 `FAULT_RECOVER`（11／12）、`FAULT_RECOVER_K`（13／14）、`FAULT_RECOVER_R`（15／16）的參數指令。
  - 事件：`PhotoEmitted` 3→5。新增 `RecoverAttempt` 3、`CamSensorDetected` 4。`StateChanged` 0、`FaultRaised` 1、`FrameTruncated` 2 不變。
  - 參數：不變（`FRAME_MAX_BYTES` 0、`JPEG_QUALITY` 1）；新增 `FAULT_RECOVER` 2、`FAULT_RECOVER_K` 3、`FAULT_RECOVER_R` 4。
- 遙測 `Status` 兩邊都是 0，不變。

## 時序模型與預設參數（`CamTiming.hpp`；SIL 測試發現，見 SSS_Mission_Status #5）

下表的感測器數字都是 **OV2640** 的，沿用原本 ESP32-CAM（內建 OV2640）時期的設定；XIAO ESP32S3 Sense 板上若偵測到 OV3660，目前也沿用這些設定。

**解析度：上下級完整錄影都是 640×480 JPEG**（DsCam 沿用 Edward 2026-11-24 決議；UsCam 是本次因硬體更換改的，見上）。
- 「144P（256×144）1～3 FPS」＝ DsCam 的**地面預覽** `IGroundPreviewLink`（`../CamLinkPacket.md`「地面預覽」），不是錄影；預覽還沒接線。

> ⚠ **下表 I2C／SCCB 的時間都是規格書計算值，未實測**；實測待 HIL（相機板上機量 SCL 波形與交易間隔）。
> OV2640 的 SCCB 數字是相機板內部（XIAO ESP32S3↔感測器）的數字。

數字都有出處（細節見 `CamTiming.hpp` 檔頭）；**相機組可再改**。

| 項目 | 值 | 出處 |
|---|---|---|
| I2C 每位元組 | 9 個 SCL 週期（8 資料＋ACK），交易開頭 1 個位址位元組 | NXP UM10204 Rev. 7.0 §3.1.6、§3.1.10 |
| ICamLink I2C 時脈 | 400 kHz（repo 既有預設） | `Esp32CamCore::kDefaultI2cClockHz`、UM10204 Fast-mode |
| 幀通知 13 B 的 I2C 時間 | (1+13)×9 / 400 kHz = 315 µs | 由上兩列算出 |
| CamLink 最大幀 68 B 的 I2C 時間 | (1+68)×9 / 400 kHz = 1552.5 µs | `../CamLinkPacket.md` 最大幀長＋上兩列 |
| SCCB 寫一個暫存器（相機板↔OV2640） | 3 phase × 9 = 27 個週期；100 kHz 下 270 µs | OmniVision SCCB Functional Spec（3-phase write） |
| SCCB 時脈（相機板↔OV2640） | 預設 100 kHz（上限 400 kHz） | esp32-camera Kconfig `SCCB_CLK_FREQ`；OV2640 DS v1.6 Table 9 |
| XCLK | 20 MHz | esp32-camera README 範例 `xclk_freq_hz` |
| `JPEG_QUALITY` | 12（0–63，越小畫質越好） | esp32-camera README 範例；`esp_camera.h` |
| 640×480 感測器最大幀率 | 30 fps（VGA 走 SVGA 模式） | OV2640 DS v1.6 p.1；esp32-camera `sensors/ov2640.c` `set_framesize()` |
| Sim 幀間隔 | 5 tick × 10 ms = 50 ms（20 fps ≤ 30 fps，有 `static_assert`） | `Esp32CamSimDevice::kSimFrameIntervalTicks` |

時間公式只算 SCL 週期（下限），不含 START／STOP 建立保持時間與 clock stretching；規格書計算值，未實測，實測待 HIL。

**沒有出處、不給數字（待冷測量）**：JPEG 一幀位元組數（看畫面與品質；sim 仍用 1024 B 占位）、20 MHz XCLK 下的實際幀率。
`JPEG_QUALITY` 是 esp32-camera 的 0–63 刻度，**不能**和 libjpeg／PIL 的 0–100 品質直接換算。

## WiFi

兩台相機都連 WiFi（`docs/hardware/PINMAP.md` §6）：DsCam 靜態 IP `192.168.4.13`、地面 UDP 埠 `4213`；UsCam `192.168.4.14`、`4214`。
本次只在 README 記錄；相機部署目前沒有 `WifiDriver` 實例。
