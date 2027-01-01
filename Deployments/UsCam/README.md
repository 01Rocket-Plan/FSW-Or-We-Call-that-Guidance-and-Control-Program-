# UsCamDeployment（上級相機獨立板）

上級相機 **XIAO ESP32S3** 的獨立板（`docs/hardware/PINMAP.md`，2026-12-30 硬體定案），**不併入** `UsMcu` 主幹（CONTRIBUTING 第 9 條）。
原本是 OV7670；舊 OV7670 驅動已從 main 移除，保留在備用分支 `Camera/ov7670-spare`。
本版是 **Linux SIL**（F´ v4.4.1）；ESP32 版跟 MCU 組 ESP32 平台 PR 一起做。

上級和下級共用 `Components/Camera/DsCam` 的驅動（`Esp32CamSim`）。

## 規格變更（因硬體更換）

上級換成 XIAO ESP32S3 後，上級也和下級一樣，把 **640×480 JPEG** 錄到相機板本機 SD（首席 2026-12-31 決定）。
PR #55（Edward 2026-11-14）定的「上級 1 fps、144p＋灰階」隨 OV7670 一起停用。這是硬體更換造成的規格變更。
感測器可能是 OV2640 或 OV3660，開機時自動偵測，見下。下傳預覽不在本次範圍，之後由無線組處理。

## 拓樸
| 實例 | 元件 | Base ID | 速率 |
|---|---|---|---|
| `usCam` | `Components.Esp32CamSim`（真機換 `Esp32Cam`，base id 0x7100） | 0x7180 | `sched1Hz`、`sched100Hz` |
| `sdLogger` | `Components.SdLoggerSim`（相機板本機 SD） | 0x2080 | 100 Hz |
| `rg100Hz`／`rg1Hz` | `Svc.ActiveRateGroup` | 0x0200／0x0300 | — |
| CdhCore／ComCcsds／FileHandling | F´ 子拓樸（指令、事件、遙測、參數、GDS） | F´ 預設 | 1 Hz |

連線：`usCam.imageOut`（2 KB 分塊，`Components.CamImageOut`）→ `sdLogger.usImageIn`。

SIL 設定（`Top/UsCamTopology.cpp`）：
- `usCam.configureIdentity(XIAO_ESP32S3, US_CAM)`：型號 `XIAO_ESP32S3`、角色 `US_CAM`。
- `usCam.configureSil(true, true)`：開機自動上電一次、READY 後自動開始擷取一次（SIL 沒有 UsMcu 送 CamLink 指令；同 DsCam）。

## 指令與事件
- 指令：`POWER_ON`、`RESET`、`CAPTURE_START`、`CAPTURE_STOP`、`STOP`、`SIM_INJECT`、`SIM_SET_FRAME`。
  `STOP` 與 `SIM_SET_FRAME` 是從舊 OV7670 驅動移到共用驅動的，所以上級沒有少這兩個指令。`STOP` 回 OFF、不清計數；`CAPTURE_STOP` 只停止擷取。
- `SIM_INJECT` 的故障編號改用 Esp32Cam 的定義（0 NONE、1 SILENT、2 NO_FRAMES、3 WRONG_MODEL、4 WRONG_ROLE），和舊 OV7670 Sim 不同。
- 開機感測器偵測成功時發 `CamSensorDetected(sensor, sensorPid)`（ACTIVITY_HI）。Sim 預設模擬 OV2640（pid 0x26）。
- 指令 opcode 相對舊 OV7670 有變：`STOP` 2→4、`CAPTURE_START` 3→2、`CAPTURE_STOP` 4→3；事件 `RecoverAttempt` 2→3、`FrameTruncated` 3→2。完整對照見 `Components/Camera/DsCam/README.md`「指令、事件、參數編號」。
- 細節見 [`Components/Camera/DsCam/README.md`](../../Components/Camera/DsCam/README.md)。

## WiFi
上級相機連 WiFi：靜態 IP `192.168.4.14`、地面 UDP 埠 `4214`（`docs/hardware/PINMAP.md` §6）。本部署目前沒有 `WifiDriver` 實例，這裡只記錄。

## 儲存設計（首席 2026-12-31 確認）

- 這塊 XIAO ESP32S3 Sense 相機板把 **640×480 JPEG** 錄到**自己板上的 microSD**。本部署保留 `sdLogger`（`SdLoggerSim`）代表相機板本機 SD。
- 完整影像**不經過 MCU**：I2C CamLink 頻寬太低；MCU 的 SPI2 SD 卡是給飛行紀錄用的。
- `CamImageOut`（`imageOut`）的用途是只把**縮圖或中繼資料**送到 MCU，不送完整影像。
- 現況（本次不改埠型別與打包、不做縮圖）：`usCam.imageOut` 接到本部署的 `sdLogger`（相機板本機 SD 的模擬），不是 MCU。核心可以把整幀切成 2 KB 分塊送出，但外殼目前沒有把影像送進核心，所以 SIL 裡 `imageOut` 不送資料。「`imageOut` 只送縮圖或中繼資料」列為後續工作。

## 跑 SIL
```bash
tools/verify/fprime_verify.sh --run 5 Components/Camera/CamTypes Components/Camera/DsCam \
  Components/Recorder/SdLogger Deployments/UsCam
```
預期看到：`CamSensorDetected`（預設 OV2640），`Esp32CamSim OFF -> INIT -> SELFTEST -> READY`（`StateChanged`）。
接 GDS：`fprime-gds` 開好後 `./Deployments_UsCam -a 127.0.0.1 -p 50000`，可以下 `STOP`、`CAPTURE_STOP`、`SIM_INJECT` 等指令。

## 已知限制（照實寫）
- `Esp32CamSim` 的模擬裝置只算幀數、**不產生像素**，所以 SIL 裡 `imageOut` 不會送資料，`sdLogger` 收不到影像（同 DsCam）。
  舊 OV7670 Sim 會產生灰階幀；換成共用驅動後，UsCam SIL 不再產生影像幀。
- `Esp32CamSim` 的影像埠 `imageOut` 還沒接上核心（既有狀態），所以上面這點之外，照片也不會從 `imageOut` 送出。
- SIL 沒有自動對 `sdLogger` 下 `START`。
- FAULT 自動重試（K＝5、R＝3）已從舊 OV7670 驅動移到共用驅動，US_CAM 預設開，所以上級和以前一樣會自動重試。見 `Components/Camera/DsCam/README.md`。

## 相機儲存與 CamLink（定案）

- 儲存定案（首席 2026-12-31）：上下級相機板各自把 JPEG 錄到自己板上的 microSD；相機部署裡的 sdLogger（SdLoggerSim）保留，代表相機板本機 SD。CamLink 只傳小型中繼資料（指令、狀態、幀數）或縮圖，不傳完整影像。
- CamLink（UsMcu ↔ 相機板）已定案（#104）：I2C。飛控側 GPIO8（SDA）／GPIO9（SCL）；相機側 XIAO ESP32S3 D4＝GPIO5（SDA）／D5＝GPIO6（SCL）；相機從機 7-bit 位址 `0x2A`（與 DsCam 相同，因為兩台在不同級的匯流排上）。依 `docs/hardware/PINMAP.md` 與公開腳位表選定，未經硬體實測。見 `Components/Camera/DsCam/ICamLink.hpp` 與全箭腳位表 `docs/hardware/PINMAP.md`。本部署的硬體已改用 XIAO ESP32S3，並使用上下級共用驅動 `Esp32CamSim`（原 OV7670 驅動已移除）。

## 還沒定
- 上級雲台已取消（PINMAP §1）。UsMcu 上的伺服是上級開傘 SG90（`ChuteServoDriver` 0x3200，GPIO4），不在這塊板子。
- CamLink 尚未完成：XIAO ESP32S3 作為 I2C 從機的實體驅動尚未實作；I2C 上拉電阻待定。

## WiFi 節點（預留，尚未接線）
- 依 [docs/hardware/PINMAP.md](../../docs/hardware/PINMAP.md)，上級相機定案硬體是 **XIAO ESP32S3**；本部署已改用 XIAO ESP32S3 的共用驅動 `Esp32CamSim`（原 OV7670 SIL 已移除）。
- WiFi 節點表（[Components/Wireless/WifiDriver/README.md](../../Components/Wireless/WifiDriver/README.md)）已預留 UsCam：靜態 IP `192.168.4.14`，地面 UDP 埠 `4214`，地面 AP `192.168.4.1`。
- 本部署拓樸尚未加入 WiFi 驅動，也不會傳送 WiFi 資料；接線留待後續處理。上方影像連線不變。
