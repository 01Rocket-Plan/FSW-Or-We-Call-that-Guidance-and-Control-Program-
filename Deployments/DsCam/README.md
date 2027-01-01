# DsCamDeployment（下級相機獨立板）

下級相機 **ESP32-CAM** 的獨立板（SSS §7），**不併入** `DsMcu` 主幹（CONTRIBUTING 第 9 條）。
本版是 **Linux SIL**（F´ v4.4.1），拓樸照 `Deployments/UsCam`；ESP32 版跟 MCU 組 ESP32 平台 PR 一起做。

## 拓樸
| 實例 | 元件 | Base ID | 速率 |
|---|---|---|---|
| `dsCam` | `Components.Esp32CamSim`（真機換 `Esp32Cam` 0x7000） | 0x7080 | `sched1Hz`、`sched100Hz` |
| `sdLogger` | `Components.SdLoggerSim`（相機板本機 SD） | 0x2080 | 100 Hz |
| `rg100Hz`／`rg1Hz` | `Svc.ActiveRateGroup` | 0x0200／0x0300 | — |
| CdhCore／ComCcsds／FileHandling | F´ 子拓樸（指令、事件、遙測、參數、GDS） | F´ 預設 | 1 Hz |

連線：`dsCam.imageOut`（2 KB 分塊，`Components.CamImageOut`）→ `sdLogger.dsImageIn`。

SIL 設定（`Top/DsCamTopology.cpp`）：`dsCam.configureSil(true, true)` → 開機自動上電一次、READY 後自動開始擷取一次
（SIL 沒有 DsMcu 送 CamLink 指令）。

## 跑 SIL
```bash
tools/verify/fprime_verify.sh --run 5 Components/Camera/CamTypes Components/Camera/DsCam \
  Components/Recorder/SdLogger Deployments/DsCam
```
預期看到：`Esp32CamSim OFF -> INIT -> SELFTEST -> READY`（`StateChanged`），遙測 `Status.frameCount` 每秒更新。
接 GDS：`fprime-gds` 開好後 `./Deployments_DsCam -a 127.0.0.1 -p 50000`，可以下 `CAPTURE_STOP`、`SIM_INJECT` 等指令。

## 已知限制（照實寫）
- `Esp32CamSim` 的模擬裝置只算幀數、**不產生像素**，所以 SIL 裡 `imageOut` 不會送資料，`sdLogger` 收不到影像；
  連線先接好，影像路徑等真機 `Esp32Cam`（或之後給 Sim 加假幀）再驗。
- SIL 沒有自動對 `sdLogger` 下 `START`（同 UsCam）。
- 地面預覽（`IGroundPreviewLink`，HTTP 144P）不在 F´ 拓樸內。

## 相機儲存與 CamLink（定案）

- 儲存定案（首席 2026-12-31）：上下級相機板各自把 JPEG 錄到自己板上的 microSD；相機部署裡的 sdLogger（SdLoggerSim）保留，代表相機板本機 SD。CamLink 只傳小型中繼資料（指令、狀態、幀數）或縮圖，不傳完整影像。

## 還沒定
- CamLink（DsMcu ↔ 相機板）：I2C。飛控側 GPIO8（SDA）／GPIO9（SCL）；相機側 XIAO ESP32S3 D4＝GPIO5（SDA）／D5＝GPIO6（SCL）；相機從機 7-bit 位址 `0x2A`。依 `docs/hardware/PINMAP.md` 與公開腳位表選定，未經硬體實測。見 `Components/Camera/DsCam/ICamLink.hpp`。本部署的硬體描述仍寫 ESP32-CAM，改為 XIAO ESP32S3 屬 C1。
- CamLink 尚未完成：本部署的 Esp32Cam 參數 I2C_PIN_SDA／I2C_PIN_SCL 預設為相機側 5／6。XIAO ESP32S3 作為 I2C 從機的實體驅動尚未實作；I2C 上拉電阻待定。
