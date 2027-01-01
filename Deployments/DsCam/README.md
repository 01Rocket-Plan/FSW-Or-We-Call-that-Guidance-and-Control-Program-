# DsCamDeployment（下級相機獨立板）

下級相機 **XIAO ESP32S3** 的獨立板（`docs/hardware/PINMAP.md`，2026-12-30 硬體定案；原本是 ESP32-CAM），**不併入** `DsMcu` 主幹（CONTRIBUTING 第 9 條）。
本版是 **Linux SIL**（F´ v4.4.1），拓樸照 `Deployments/UsCam`；ESP32 版跟 MCU 組 ESP32 平台 PR 一起做。
驅動 `Components/Camera/DsCam` 現在上下級共用，見 [`Components/Camera/DsCam/README.md`](../../Components/Camera/DsCam/README.md)。

## 拓樸
| 實例 | 元件 | Base ID | 速率 |
|---|---|---|---|
| `dsCam` | `Components.Esp32CamSim`（真機換 `Esp32Cam` 0x7000） | 0x7080 | `sched1Hz`、`sched100Hz` |
| `sdLogger` | `Components.SdLoggerSim`（相機板本機 SD） | 0x2080 | 100 Hz |
| `rg100Hz`／`rg1Hz` | `Svc.ActiveRateGroup` | 0x0200／0x0300 | — |
| CdhCore／ComCcsds／FileHandling | F´ 子拓樸（指令、事件、遙測、參數、GDS） | F´ 預設 | 1 Hz |

連線：`dsCam.imageOut`（2 KB 分塊，`Components.CamImageOut`）→ `sdLogger.dsImageIn`。

SIL 設定（`Top/DsCamTopology.cpp`）：`dsCam.configureSil(true, true)` → 開機自動上電一次、READY 後自動開始擷取一次
（SIL 沒有 DsMcu 送 CamLink 指令）。型號與角色用預設：`XIAO_ESP32S3`、`DS_CAM`。

完整錄影：640×480 JPEG，存相機板本機 SD（不變）。

## WiFi
下級相機連 WiFi：靜態 IP `192.168.4.13`、地面 UDP 埠 `4213`（`docs/hardware/PINMAP.md` §6）。本部署目前沒有 `WifiDriver` 實例，這裡只記錄。

## 儲存設計（首席 2026-12-31 確認）

- 這塊 XIAO ESP32S3 Sense 相機板把 **640×480 JPEG** 錄到**自己板上的 microSD**。本部署保留 `sdLogger`（`SdLoggerSim`）代表相機板本機 SD。
- 完整影像**不經過 MCU**：I2C CamLink 頻寬太低；MCU 的 SPI2 SD 卡是給飛行紀錄用的。
- `CamImageOut`（`imageOut`）的用途是只把**縮圖或中繼資料**送到 MCU，不送完整影像。
- 現況（本次不改埠型別與打包、不做縮圖）：`dsCam.imageOut` 接到本部署的 `sdLogger`（相機板本機 SD 的模擬），不是 MCU。核心可以把整幀切成 2 KB 分塊送出，但外殼目前沒有把影像送進核心，所以 SIL 裡 `imageOut` 不送資料。「`imageOut` 只送縮圖或中繼資料」列為後續工作。

## 跑 SIL
```bash
tools/verify/fprime_verify.sh --run 5 Components/Camera/CamTypes Components/Camera/DsCam \
  Components/Recorder/SdLogger Deployments/DsCam
```
預期看到：`CamSensorDetected`（Sim 預設 OV2640，pid 0x26），`Esp32CamSim OFF -> INIT -> SELFTEST -> READY`（`StateChanged`），遙測 `Status.frameCount` 每秒更新。
接 GDS：`fprime-gds` 開好後 `./Deployments_DsCam -a 127.0.0.1 -p 50000`，可以下 `STOP`、`CAPTURE_STOP`、`SIM_INJECT` 等指令。

## 已知限制（照實寫）
- `Esp32CamSim` 的模擬裝置只算幀數、**不產生像素**，所以 SIL 裡 `imageOut` 不會送資料，`sdLogger` 收不到影像；
  連線先接好，影像路徑等真機 `Esp32Cam`（或之後給 Sim 加假幀）再驗。
- SIL 沒有自動對 `sdLogger` 下 `START`（同 UsCam）。
- 地面預覽（`IGroundPreviewLink`，HTTP 144P）不在 F´ 拓樸內。

## 相機儲存與 CamLink（定案）

- 儲存定案（首席 2026-12-31）：上下級相機板各自把 JPEG 錄到自己板上的 microSD；相機部署裡的 sdLogger（SdLoggerSim）保留，代表相機板本機 SD。CamLink 只傳小型中繼資料（指令、狀態、幀數）或縮圖，不傳完整影像。
- CamLink（DsMcu ↔ 相機板）已定案（#104）：I2C。飛控側 GPIO8（SDA）／GPIO9（SCL）；相機側 XIAO ESP32S3 D4＝GPIO5（SDA）／D5＝GPIO6（SCL）；相機從機 7-bit 位址 `0x2A`。依 `docs/hardware/PINMAP.md` 與公開腳位表選定，未經硬體實測。見 `Components/Camera/DsCam/ICamLink.hpp`。本部署的硬體已改用 XIAO ESP32S3，並使用上下級共用驅動 `Esp32CamSim`。

## 還沒定
- CamLink 尚未完成：本部署的 Esp32Cam 參數 I2C_PIN_SDA／I2C_PIN_SCL 預設為相機側 5／6。XIAO ESP32S3 作為 I2C 從機的實體驅動尚未實作；I2C 上拉電阻待定。
- 指令 opcode 相對 main 有變：`SIM_INJECT` 4→5；新增 `STOP` 4、`SIM_SET_FRAME` 6；事件 `PhotoEmitted` 3→5。完整對照見 `Components/Camera/DsCam/README.md`「指令、事件、參數編號」。
- FAULT 自動重試（K／R，自舊上級 OV7670 驅動移入共用驅動）：下級 DS_CAM 預設**關**，維持原本行為，進 FAULT 後停在 FAULT。上級 US_CAM 預設開。見 `Components/Camera/DsCam/README.md`。
