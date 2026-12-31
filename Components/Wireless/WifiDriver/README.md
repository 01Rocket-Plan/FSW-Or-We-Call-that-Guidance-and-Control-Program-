# WifiDriver（100 m 任務 WiFi 主鏈驅動）

- Base ID：`0x8900`；Sim `WifiDriverSim` `0x8980`（＝+0x80）
- 定位：2026-12-18 決定將 100 m 任務的箭地鏈路由 LoRa 改為一般 WiFi。建置時透過 `LINK_PHY` 選擇載體（**預設 `WIFI`**）。**LoRa 已全面棄用**；LoRa 驅動（`RfDriver`，`0x8400`）與 `LINK_PHY=LORA` 建置選項目前仍在，待無線組另開 PR 移除。BLE（`BleDriver`，`0x8800`）保留為現有備用選項。
- 同一套驅動是通用 UDP 資料報管道，**不解析或改寫幀內容**。

## 網路架構（地面 AP＋四個 STA）

- **地面站**：WiFi AP（路由器），預設 IP `192.168.4.1`（可設定）。
- **箭上與相機 ESP32**：STA 客戶端，使用**固定靜態 IP**（`staticIp != 0` 時關閉 DHCP；設為 0 則沿用 DHCP），並各自把遙測送到地面站上**不同的 UDP 埠**，地面端以目的埠區分來源節點。
- **遙測承載**：UDP，一個資料報恰好一幀，不用 TCP、不阻塞等待重傳，送不出去就丟並計數。
- **RX 逐包邊界**：RX 採固定槽位環形緩衝（4 槽 × 512 B，零堆積配置），`readBytes()` 每次最多彈出一包完整資料報，絕不把多包小資料報黏成一包；超長或槽滿時整包丟棄並計入 `RxOverflowDrops`。
- **IPv4 參數位元組序**：`peerIp`、`staticIp`、`subnetMask`、`gatewayIp` 皆以主機整數大端四段 `(a<<24)|(b<<16)|(c<<8)|d` 存放（例如 `192.168.4.1`＝`0xC0A80401`、`255.255.255.0`＝`0xFFFFFF00`）。`staticIp != 0` 時會驗證連續合法遮罩、不可為網段／廣播位址，且若有設閘道則須與 `staticIp` 同子網且不相等；不合法設定會被拒絕並保留原本安全設定。

### IP 與埠表（依 [docs/hardware/PINMAP.md](../../../docs/hardware/PINMAP.md) §6；全部做成參數）

| 節點 | 對應部署 | 角色 | 靜態 IP | 地面 UDP 埠 |
|---|---|---|---|---|
| 地面站 | — | AP | 192.168.4.1 | 見右欄，每個客戶端一個埠 |
| 下級 ESP32-S3 | `DsMcu` | STA | 192.168.4.11 | 4211 |
| 上級 ESP32-S3 | `UsMcu` | STA | 192.168.4.12 | 4212 |
| 下級相機 XIAO ESP32S3 | `DsCam` | STA | 192.168.4.13 | 4213 |
| 上級相機 XIAO ESP32S3 | `UsCam` | STA | 192.168.4.14 | 4214 |

## 如何選擇載體（`LINK_PHY`）

`DsMcu` 與 `UsMcu` 拓樸皆使用穩定實例名稱 `linkDriver`，連線只寫一次，在 CMake 設定時替換元件型別與 Base ID（`UsMcu` 僅支援 `LINK_PHY=WIFI`，選 `LORA` 會明確報錯）：

```bash
# 預設 WiFi（WifiDriverSim, 0x8980）
cmake .. -DLINK_PHY=WIFI

# LoRa（RfDriverSim, 0x8480）：已全面棄用，僅為現存選項，待另開 PR 移除
cmake .. -DLINK_PHY=LORA

# BLE（目前 BleDriverSim 尚無 F´ 外殼，選擇會明確建置失敗）
cmake .. -DLINK_PHY=BLE
```

無 WiFi 的備用 MCU 目標（例如 STM32WB55，`TARGET_SUPPORTS_WIFI=OFF`）選擇 `LINK_PHY=WIFI` 時會明確建置失敗，不會假裝成功。

## 非阻塞重連

- STA 斷線時，`WifiReconnectLogic` 以指數退避（參數 `reconnectInitMs` 預設 500 ms，`reconnectMaxMs` 預設 5000 ms）呼叫非阻塞的 `IWifiHal::requestReconnect()`。
- 真機 ESP-IDF HAL 由 `WIFI_EVENT_STA_DISCONNECTED` 事件回呼或獨立低優先重連任務處理，**絕不可**在控制迴圈或 `run()` 內寫 `WiFi.begin()` 加 `while (!connected)`。
- 控制迴圈只讀 `linkUp()` 狀態；重連次數記入遙測 `ReconnectCount`。

## 上行緩衝與 `WifiRestart` throttle

- `WifiDriver::onUplink`、`WifiDriverSim::onUplink` 與 `RfDriverCore::stepRx` 均對齊 512 B（`kWifiMaxFrame`），256～512 B 的上行資料報不被截斷；超過 512 B 仍整包丟並計入 `RxOverflowDrops`。LoRa 幀上限與行為不變（≤255 B）。
- `WifiRestart` 事件加上 `throttle 20`，與 `WifiLinkUp`／`WifiLinkDown` 一致。

## 憑證

SSID／密碼只由 `IWifiCredStore`（真機由平台從 NVS 或外部設定實作）載入，**不是** FPP 參數，也不會寫進日誌、事件或遙測。**不支援無密碼 Open WiFi**（空密碼一律拒絕並進 FAULT）。測試僅使用明顯假值（`TEST-WIFI-SSID`／`test-wifi-pass-fake`）。

## 其他節點日後接法

目前五個 SIL 部署中，`DsMcu`（`192.168.4.11:4211`）與 `UsMcu`（`192.168.4.12:4212`，僅下行、無上行）皆已接上 WiFi 下行鏈。`DsCam` 與 `UsCam` 的部署接線尚未完成；上表為它們預留 IP 與埠（`UsCam` 為 `192.168.4.14`＝`0xC0A8040E`，埠 `4214`）。`UsCam` 部署目前仍使用 OV7670 模擬驅動，改為 XIAO ESP32S3 由相機組負責。倉庫內目前沒有地面端「埠 → 節點」的對照程式。日後 `DsCam` 或 `UsCam` 接上無線驅動時：
- 沿用相同的 `linkDriver` 與 `LINK_PHY` 機制；
- 依上表調整該部署的 `staticIp`、`localPort` 與 `peerPort` 參數（`UsMcu`：`192.168.4.12`／`4212`；`DsCam`：`192.168.4.13`／`4213`；`UsCam`：`192.168.4.14`／`4214`），`peerIp` 與 `gatewayIp` 均指向地面 AP（`192.168.4.1`）。

## 自測

```bash
bash Components/Wireless/WifiDriver/run_host_tests.sh
CXXFLAGS="-fsanitize=address,undefined -g" bash Components/Wireless/WifiDriver/run_host_tests.sh
bash tools/verify/fprime_verify.sh --ut --run 3
```
