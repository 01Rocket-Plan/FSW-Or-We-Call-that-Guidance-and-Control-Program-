# DsCam（ESP32-CAM 模組，內建感測器 OV2640）

- 負責：相機組（Arthur）／子Bot1
- FPP 宣告：型號 `ESP32_CAM`、角色 `DS_CAM`
- 共用型別：`Components/Camera/CamTypes`（FPP 自動碼；2026-11-10 起不准手寫同名 C++ 型別，issue #36）
- 範圍：`Esp32CamCore` + `Esp32CamSimDevice` + F´ 外殼 `Esp32Cam`／`Esp32CamSim`
- 飛控連線：I2C → `ICamLink`；時脈預設 400 kHz。CamLink 腳位與位址（C2，依 `docs/hardware/PINMAP.md`）如下，皆為**規格書／公開腳位表選定值，未經硬體實測**（實測待 HIL）：
  - 相機側（XIAO ESP32S3 Sense，上下級相同）：SDA＝D4＝GPIO5，SCL＝D5＝GPIO6（`ICamLink.hpp` 的 `kXiaoPinSda`／`kXiaoPinScl`，也是 `CamI2cConfig` 的預設）。選這兩腳是因為 Seeed 腳位表把它們列為預設 I2C 腳，而且不在 Sense 相機（GPIO10～18、38、39、40、47、48）、SD 卡槽（GPIO21、7、8、9）、麥克風（GPIO41、42）佔用的腳內，也不是 strapping／USB／UART0 腳。
  - 飛控側（DsMcu／UsMcu）：SDA＝GPIO8，SCL＝GPIO9（kFcPinSda／kFcPinScl），保留供之後飛控側使用。Esp32Cam 實際部署在相機板 Deployments/DsCam（SIL 用 Esp32CamSim，真機換 Esp32Cam），所以參數 I2C_PIN_SDA／I2C_PIN_SCL 的預設是相機側 5／6；XIAO 的 GPIO8／9 是 microSD SPI。這兩個參數目前只被記錄、沒有接到實體 I2C 驅動。
  - 7-bit 位址：`0x2A`（相機為從機；`kAddr7`，參數 `I2C_ADDR` 預設也改為 `0x2A`）。上下級相機各自接在該級 MCU 的 I2C0 上，是兩條分開的匯流排，所以兩台同址。`0x2A` 避開同匯流排的 ICM-20948 0x69、BME680 0x77、MPU6050 0x68，以及 NXP UM10204 Table 4 的保留位址 0x00～0x07、0x78～0x7F。
  - 新增單元測試 `test/CamLinkI2cPinsTest.cpp` 檢查上述常數。原本的 placeholder 常數 `kPinSdaPlaceholder`／`kPinSclPlaceholder` 與 `Esp32Cam_I2C_*_PLACEHOLDER` 已移除。
  - 本次不改 CamLink 幀格式、APID、拓樸與 MCU 交握邏輯；`Esp32Cam` 仍以 Drv.I2c（主機寫入）方式送出，XIAO 作為 I2C 從機的實體驅動尚未實作。 Esp32Cam.fpp 首行仍保留舊稱「飛控側驅動」。CamLink 的 I2C 上拉電阻待定。
- 儲存定案（首席 2026-12-31）：上下級相機板各自把 JPEG 錄到自己板上的 microSD；相機部署裡的 sdLogger（SdLoggerSim）保留，代表相機板本機 SD。CamLink 只傳小型中繼資料（指令、狀態、幀數）或縮圖，不傳完整影像。
- 完整錄影：ESP32-CAM 本機 SD（`ILocalSdStore`）；預覽：`IGroundPreviewLink`（不經 ICamLink／遙測）
- 影像埠：`Components.CamImageOut`（與上級相機共用，issue #32）：2KB `Fw.Buffer` 分塊，`frameNumber`/`chunkIndex`/`CamChunkFlag`；`FRAME_MAX_BYTES` 截斷不計 `photoCount`、維持 READY
- **編號（issue #75，SIL 測試發現）**：本機錄影通知與影像埠照片分開計數。
  - `imageOut.frameNumber`＝照片編號，從 1 連續加一；缺號才代表照片沒送到，或被截斷而未計入。
  - `CamStatus.frameCount`＝本機錄影通知次數（`recFrameCount`；ICamLink `FRAME_NOTIFY`，sim 約 20 次／秒）。照片不再與錄影共用這個計數器，所以照片號碼不會再跳成 #21、#42。
  - 每張成功送出的照片會記下當時的 `recFrameRef`（已收到的錄影幀數；0＝還沒有錄影幀），並發事件 `PhotoEmitted(photoNumber, recFrameRef)`，方便兩邊對時。不改 `CamImageOut` 埠型別、不改 `CamStatus` 欄位（欄位不變）、不改 ICamLink 幀通知格式。
- Rate groups：1 Hz／100 Hz；不碰 1 kHz；不 sleep、不讀系統時間做逾時、不動態配置

封包提案見 `../CamLinkPacket.md`。
- **驗證**：`tools/verify/fprime_verify.sh --ut Components/Camera/CamTypes Components/Camera/DsCam`（host 測試已搬進 F´ UT／gtest）

## 時序模型與預設參數（`CamTiming.hpp`；SIL 測試發現，見 SSS_Mission_Status #5）

相機型號（首席 2026-11-18 確認）：**DsCam（下級）＝ ESP32-CAM 模組，內建感測器 OV2640**，下表的感測器數字都是 OV2640 的。
上級（主）相機 UsCam 是 **OV7670**（`../Ov7670Driver`，沒有硬體 JPEG）；**OV3640** 只是停在 fork 分支的備援、不在 main。三者規格不要混用。

**解析度（Edward 2026-11-24 決議）：DsCam 完整錄影維持 640×480 JPEG。** 別和下面兩個搞混：
- 「144p 灰階 1 fps」＝上級 UsCam（OV7670，PR #55；`../Ov7670Driver/Ov7670Driver.fpp`），已實作。
- 「144P（256×144）1～3 FPS」＝ DsCam 的**地面預覽** `IGroundPreviewLink`（`../CamLinkPacket.md`「地面預覽」），不是錄影；預覽還沒接線。

> ⚠ **下表 I2C／SCCB 的時間都是規格書計算值，未實測**；實測待 HIL（相機板上機量 SCL 波形與交易間隔）。
> OV2640 的 SCCB 數字只適用 ESP32-CAM 模組內部（ESP32↔OV2640）；上級 OV7670 的 SCCB 時序未建模、不給數字（待 HIL）。

數字都有出處（細節見 `CamTiming.hpp` 檔頭）；**相機組可再改**。

| 項目 | 值 | 出處 |
|---|---|---|
| I2C 每位元組 | 9 個 SCL 週期（8 資料＋ACK），交易開頭 1 個位址位元組 | NXP UM10204 Rev. 7.0 §3.1.6、§3.1.10 |
| ICamLink I2C 時脈 | 400 kHz（repo 既有預設） | `Esp32CamCore::kDefaultI2cClockHz`、UM10204 Fast-mode |
| 幀通知 13 B 的 I2C 時間 | (1+13)×9 / 400 kHz = 315 µs | 由上兩列算出 |
| CamLink 最大幀 68 B 的 I2C 時間 | (1+68)×9 / 400 kHz = 1552.5 µs | `../CamLinkPacket.md` 最大幀長＋上兩列 |
| SCCB 寫一個暫存器（ESP32↔OV2640） | 3 phase × 9 = 27 個週期；100 kHz 下 270 µs | OmniVision SCCB Functional Spec（3-phase write） |
| SCCB 時脈（ESP32↔OV2640） | 預設 100 kHz（上限 400 kHz） | esp32-camera Kconfig `SCCB_CLK_FREQ`；OV2640 DS v1.6 Table 9 |
| XCLK | 20 MHz | esp32-camera README 範例 `xclk_freq_hz` |
| `JPEG_QUALITY` | 12（0–63，越小畫質越好） | esp32-camera README 範例；`esp_camera.h` |
| 640×480 感測器最大幀率 | 30 fps（VGA 走 SVGA 模式） | OV2640 DS v1.6 p.1；esp32-camera `sensors/ov2640.c` `set_framesize()` |
| Sim 幀間隔 | 5 tick × 10 ms = 50 ms（20 fps ≤ 30 fps，有 `static_assert`） | `Esp32CamSimDevice::kSimFrameIntervalTicks` |

時間公式只算 SCL 週期（下限），不含 START／STOP 建立保持時間與 clock stretching；規格書計算值，未實測，實測待 HIL。

**沒有出處、不給數字（待冷測量）**：JPEG 一幀位元組數（看畫面與品質；sim 仍用 1024 B 占位）、20 MHz XCLK 下的實際幀率。
`JPEG_QUALITY` 是 esp32-camera 的 0–63 刻度，**不能**和 libjpeg／PIL 的 0–100 品質直接換算。
