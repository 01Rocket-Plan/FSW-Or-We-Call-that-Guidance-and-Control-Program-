# 01Rocket 全箭硬體基準與腳位表（ESP32-S3）

- 狀態：**v1.0 草案（硬體基準）**，2026-12-30。取代各處「MCU 組 v0.1 草案」的腳位（例如 `Components/Servo/Pwm/ServoPwmPins.hpp`）。
- 範圍：只定硬體基準與腳位分配，**不改任何程式邏輯**。程式端要跟著改的地方列在 §9「後續工作包」。
- 依據：Edward 2026-12-30 定案的硬體方案（團隊共用區 FreeCAD 檔）與同日回覆；腳位限制依 Espressif 規格書（§2）。
- 本文件是公開 repo 的一部分：不含任何金鑰、密碼或憑證。WiFi SSID／密碼不寫在這裡（見 `Components/Wireless/WifiDriver/README.md`「憑證」）。

## 1. 硬體基準總表

| 項目 | 定案 | 備註 |
|---|---|---|
| 箭體 | 兩級，外徑 **90 mm**、內徑 **80 mm**，長 **1.1 m**（不含尾端外掛相機盒） | OD90／ID80；舊 README 寫的 Ø80 是內徑 |
| 發動機 | CTI **Pro24-3G** 外殼、**74F85** 藥柱 | 兩個名稱指同一顆發動機 |
| DsMcu（下級飛控） | **ESP32-S3**，開發階段用 ESP32-S3-DevKitC-1-N8R8；正式硬體是自製 PCB，模組 **ESP32-S3-WROOM-1-N8R8** | 雙核 |
| UsMcu（上級飛控） | 同 DsMcu：ESP32-S3-WROOM-1-N8R8 | 雙核 |
| 尾翼舵機 | **4×SG90**，下級尾段 4 片尾翼各一顆 | 控制方式照舊 |
| 級間分離 | **2×MG92B**，左右各一顆（0°／180°）；分離時長臂往外轉 5～10° 釋放上級 | 控制方式照舊設定。舊軟體寫 3×MG996R，**過時** |
| 下級降落傘 | **沒有作動器**：傘塞在傘艙，靠一條可斷的脆弱繩連著上級；分離時脆弱繩把下級傘扯出，同時斷開 | FlightMode 仍會發出下級開傘指令（`chuteCmdOut`／`ChuteDsCommanded`），**這個指令沒有硬體接收端**。本次不改 FlightMode |
| 上級降落傘 | **1×SG90**，轉 90° 開上蓋；**依計時器**執行 | 目前 repo 沒有上級開傘驅動元件 |
| 上級雲台 | **取消**（遙測畫面不可行，也塞不下） | 舊軟體的 2×SG90 雲台（`gimbalServoDriver` 0x3200）**過時** |
| GNSS | **保留**，裝在 PCB 上，UART 介面；沿用 repo 既有設計（TEL0157，`GnssDriver` 0x5000） | 規劃在 DsMcu；安裝在哪一級見 §8 |
| IMU／氣壓計 | 沿用 repo 既有設計：DS ICM-20948（I2C）、DS BME680（I2C）、US MPU6050（I2C） | 型號未經 CAD 確認，見 §8 |
| DHT | 上級 MCU 板含 DHT（repo 設計為 DHT22，單線） | |
| SD 紀錄 | 上級有 SD 卡槽；下級是否有 SD 未知 | 卡：Micro SDHC UHS-I 16GB（既有定案） |
| 下級相機 DsCam | **XIAO ESP32S3**（相機），尾端外掛相機盒 | DsCam 部署仍假設 ESP32-CAM（OV2640），**待相機組改** |
| 上級相機 UsCam | **XIAO ESP32S3**（相機），上級底部相機盒，鏡頭朝下 | 舊軟體寫 OV7670，**過時** |
| WiFi | **WiFi 主鏈**；四個 ESP32 節點都連 WiFi：DsMcu、UsMcu、DsCam、UsCam | 見 §6 |
| 電源 | 下級 **4×AA**（應為鹼性，未確認）；上級 **AAA 電池座**左右各一（每座顆數未知）；電壓尚未計算；可加小型穩壓模組 | 見 §5 |
| 箭對架 UART（臍帶）與夾持槽 | **延後處理**（TBD） | DsMcu 預留 UART2：GPIO47／48 |
| 發射架 | **延後處理** | TBD |
| 分離偵測開關 | 未知 | 預留一個可選的離散輸入 |
| LoRa | **全面棄用** | 日後若需要長距離鏈路，優先考慮藍牙或 nRF（法規考量）；BLE 保留為現有備用選項 |

## 2. ESP32-S3-WROOM-1-N8R8 腳位限制（出處）

出處：
- [S3-DS] Espressif *ESP32-S3 Series Datasheet* v2.2：§2.3.4 Restrictions for GPIOs、§2.3.5 Table 2-9 Peripheral Pin Assignment、§3 Table 3-1 Strapping Pins、ADC 章節的 ADC2 註記。
- [WROOM] Espressif *ESP32-S3-WROOM-1 & WROOM-1U Datasheet* v1.8：Table 3-1 Pin Definitions 與註 b。

| GPIO | 限制 | 出處 | 本表處理 |
|---|---|---|---|
| GPIO26～32 | 接到模組內建 flash／PSRAM（SPI0/1），不建議作他用；WROOM-1 沒有引出 | [S3-DS] §2.3.5 P4；[WROOM] Table 3-1 | **不用** |
| GPIO33、34 | 八線 PSRAM 用；WROOM-1 沒有引出 | [S3-DS] §2.3.5 P3；[WROOM] Table 3-1 | **不用** |
| GPIO35、36、37 | N8R8 內建八線（Octal）SPI PSRAM，這三腳接到 PSRAM，不能作他用 | [WROOM] Table 3-1 註 b | **不用** |
| GPIO0、3、45、46 | Strapping 腳，重置時的電位決定開機模式等 | [S3-DS] §2.3.5 P3、§3 Table 3-1 | **不用於飛行 I/O** |
| GPIO19、20 | USB D−／D+（USB Serial/JTAG） | [S3-DS] §2.3.4 | **保留給 USB，不用** |
| GPIO43、44 | UART0（TXD0／RXD0），常用於燒錄與主控台 | [S3-DS] §2.3.5 P3；[WROOM] Table 3-1 | **保留給主控台，不用** |
| GPIO39～42 | JTAG（MTCK／MTDO／MTDI／MTMS） | [S3-DS] §2.3.5 P3 | 可用，但優先保留給除錯；本表未分配 |
| GPIO15、16 | 可作 32.768 kHz 晶振腳（XTAL_32K_P／N） | [WROOM] Table 3-1 | 本設計不用外接 32 kHz 晶振，可作一般 GPIO |
| ADC2（GPIO11～20） | ADC2 不能和 WiFi 同時使用 | [S3-DS] ADC 章節註記 | 電池 ADC **只用 ADC1**（GPIO1～10） |
| LEDC | 8 個通道 | [S3-DS] 功能列表「LED PWM controller, up to 8 channels」 | 每顆 MCU 最多 8 路 PWM |
| UART | 3 組 UART（UART0／1／2），可經 GPIO matrix 指到任意腳 | [S3-DS] 功能列表 | UART0 留主控台，UART1／UART2 給週邊 |

可用於飛行 I/O 的腳：GPIO1、2、4～18、21、38～42、47、48（其中 39～42 優先留給 JTAG）。

> 注意：`ServoPwmPins.hpp` 的舊草案用了 GPIO25、26、27、32、33。ESP32-S3 **沒有 GPIO22～25**，GPIO26、27、32 屬 flash／PSRAM，GPIO33 未引出，所以舊草案不能直接搬到 ESP32-S3。
> 另外 ESP32-S3 的 LEDC 只有一種速度模式；ESP-IDF 文件寫明「All the timers and channels in the ESP32-S3's LED PWM Controller only support low speed mode」（ESP-IDF Programming Guide, ESP32-S3, LED Control (LEDC)）。舊草案「全部 high-speed、禁止 low-speed」是 ESP32（非 S3）的用法，`kLedcSpeedMode = 0` 在 ESP32-S3 上對應的是唯一的 low-speed 模式，移植時註解與政策要改（伺服組／MCU 組）。

## 3. DsMcu（下級，ESP32-S3-WROOM-1-N8R8）腳位表

| GPIO | 功能 | 週邊 | 方向 | 狀態 |
|---|---|---|---|---|
| 4 | 尾翼 SG90 #1（TAIL_1） | LEDC ch 0，timer 0，50 Hz | 輸出 | 分配 |
| 5 | 尾翼 SG90 #2（TAIL_2） | LEDC ch 1 | 輸出 | 分配 |
| 6 | 尾翼 SG90 #3（TAIL_3） | LEDC ch 2 | 輸出 | 分配 |
| 7 | 尾翼 SG90 #4（TAIL_4） | LEDC ch 3 | 輸出 | 分配 |
| 15 | 分離 MG92B 左（SEP_L） | LEDC ch 4 | 輸出 | 分配 |
| 16 | 分離 MG92B 右（SEP_R） | LEDC ch 5 | 輸出 | 分配 |
| 8 | I2C0 SDA：ICM-20948（0x69）、BME680（0x77）、CamLink（DsCam 的 XIAO ESP32S3，位址 TBD） | I2C0 | 雙向 | 分配；CamLink 是否保留見 §8 |
| 9 | I2C0 SCL | I2C0 | 輸出 | 分配 |
| 17 | GNSS UART1 TX → GNSS RX | UART1 | 輸出 | 分配 |
| 18 | GNSS UART1 RX ← GNSS TX | UART1 | 輸入 | 分配 |
| 10 | 電池電壓 ADC（ADC1_CH9），經分壓 | ADC1 | 類比輸入 | 分配；分壓比 TBD（電源組） |
| 21 | 分離偵測開關（可選） | GPIO 輸入 | 輸入 | **預留**，有無開關未知 |
| 47 | 臍帶 UART2 TX（箭→架） | UART2 | 輸出 | **預留，TBD**（延後處理） |
| 48 | 臍帶 UART2 RX（架→箭） | UART2 | 輸入 | **預留，TBD**（延後處理） |
| 11 | SD SPI MOSI | SPI2 | 輸出 | **預留**，下級有無 SD 未知 |
| 12 | SD SPI SCK | SPI2 | 輸出 | 預留 |
| 13 | SD SPI MISO | SPI2 | 輸入 | 預留 |
| 14 | SD SPI CS | SPI2 | 輸出 | 預留 |
| 43、44 | UART0 主控台 | UART0 | — | 保留 |
| 19、20 | USB | — | — | 保留 |
| 1、2、38～42 | 未分配 | — | — | 備用 |

尾翼編號 TAIL_1..4 對應實體哪一片尾翼，沿用 Controller 的分配（1／3 片管俯仰、2／4 片管偏航），安裝方向由 ActuatorMgr 的 `dir` 參數處理。

## 4. UsMcu（上級，ESP32-S3-WROOM-1-N8R8）腳位表

| GPIO | 功能 | 週邊 | 方向 | 狀態 |
|---|---|---|---|---|
| 4 | 上級開傘 SG90 | LEDC ch 0，timer 0，50 Hz | 輸出 | 分配（驅動元件尚未有） |
| 8 | I2C0 SDA：MPU6050（0x68） | I2C0 | 雙向 | 分配 |
| 9 | I2C0 SCL | I2C0 | 輸出 | 分配 |
| 5 | DHT22 資料線 | RMT（單線） | 雙向 | 分配 |
| 11 | SD SPI MOSI | SPI2 | 輸出 | 分配（SPI 或 SDMMC 由紀錄組確認） |
| 12 | SD SPI SCK | SPI2 | 輸出 | 分配 |
| 13 | SD SPI MISO | SPI2 | 輸入 | 分配 |
| 10 | SD SPI CS | SPI2 | 輸出 | 分配 |
| 1 | 電池電壓 ADC（ADC1_CH0），經分壓 | ADC1 | 類比輸入 | 分配；分壓比 TBD |
| 21 | 分離偵測開關（可選） | GPIO 輸入 | 輸入 | **預留** |
| 17、18 | UART1 | UART1 | — | 備用（若 GNSS 改裝上級則給 GNSS） |
| 43、44 | UART0 主控台 | UART0 | — | 保留 |
| 19、20 | USB | — | — | 保留 |
| 2、6、7、14～16、38～42、47、48 | 未分配 | — | — | 備用 |

上級雲台取消，所以 UsMcu 沒有雲台 PWM。

## 5. 電源軌草圖（門檻 TBD，交電源組）

```
下級（DsMcu）                                  上級（UsMcu）
4×AA（應為鹼性，未確認）                        AAA 電池座 ×2（串並聯方式、每座顆數未知）
   │                                              │
   ├──────────────► BATT_MAIN ──分壓──► GPIO10 (ADC1_CH9)
   │                                              ├────► BATT_MAIN ──分壓──► GPIO1 (ADC1_CH0)
   ├──► 穩壓 A（小型模組，型式 TBD）──► 3V3 邏輯：ESP32-S3、IMU、氣壓計、GNSS、SD
   │                                              ├──► 穩壓 A（TBD）──► 3V3 邏輯：ESP32-S3、MPU6050、DHT、SD
   └──► 穩壓 B（TBD；SG90／MG92B 供電）──► 舵機電源：4×SG90、2×MG92B
                                                  └──► 穩壓 B（TBD）──► 舵機電源：開傘 SG90

分壓（兩級相同接法）：
  BATT_MAIN ──[ R1 ]──┬──[ R2 ]── GND
                      └──► ADC1 腳（並聯 100 nF 到 GND，建議）
  V_adc = V_batt × R2 / (R1 + R2)；須保證電池最高電壓時 V_adc ≤ 3.3 V（ADC 衰減設定由電源組定）
  PowerMonitor 參數 DIVIDER_BATT_MAIN = (R1 + R2) / R2
```

- 4×AA 鹼性新電池約 6 V，放電後會下降；舵機供電的電壓範圍要由電源組確認，必要時用升降壓模組。這裡不給數字結論。
- `PowerMonitor` 監看 BATT_MAIN／SERVO_5V／LOGIC_3V3 三軌；本表只分配 BATT_MAIN 的 ADC 腳。SERVO_5V、LOGIC_3V3 是否另外量測、用哪一腳：TBD（備用腳見 §3、§4）。
- 欠壓門檻（UV_WARN／UV_SHED／UV_CRITICAL）、分壓電阻值、穩壓模組型號：**全部 TBD，交電源組**。
- 兩塊相機板（上下級皆為 XIAO ESP32S3）的供電來源：TBD。

## 6. WiFi 節點表（4 節點）

地面站是 AP，預設 `192.168.4.1`；各節點是 STA，用固定靜態 IP，各自送到地面站不同的 UDP 埠（見 `Components/Wireless/WifiDriver/README.md`）。

| 節點 | 部署 | 硬體 | 靜態 IP | 地面 UDP 埠 | 狀態 |
|---|---|---|---|---|---|
| 地面站 | — | AP（路由器／手機熱點／筆電熱點） | 192.168.4.1 | — | 既有 |
| 下級飛控 | `DsMcu` | ESP32-S3 | 192.168.4.11 | 4211 | 既有（暫定） |
| 上級飛控 | `UsMcu` | ESP32-S3 | 192.168.4.12 | 4212 | 既有（暫定） |
| 下級相機 | `DsCam` | XIAO ESP32S3 | 192.168.4.13 | 4213 | 既有（暫定） |
| 上級相機 | `UsCam` | XIAO ESP32S3 | **192.168.4.14** | **4214** | **本次提議**，待確認 |

- 若地面 AP 不是 192.168.4.x 網段（例如手機熱點），所有 IP 要一起改成該網段；IP 都是參數。
- **主鏈是 WiFi。LoRa 全面棄用。** BLE（`BleDriver`）保留為現有備用選項。日後若需要長距離鏈路，優先考慮藍牙或 nRF（法規考量）。現有 LoRa 驅動與 `LINK_PHY=LORA` 建置選項由無線組另開 PR 移除（§9），本次不刪除程式。

## 7. 相機節點介面

上下級相機都是 **XIAO ESP32S3**。現有軟體：DsCam 部署仍假設 ESP32-CAM（OV2640），UsCam 部署仍假設 OV7670，兩者都待相機組改為 XIAO ESP32S3。

| 介面 | DsCam（XIAO ESP32S3，尾端外掛） | UsCam（XIAO ESP32S3，上級底部朝下） |
|---|---|---|
| 影像感測器 | XIAO ESP32S3 Sense 相機（腳位由板子固定） | XIAO ESP32S3 Sense 相機（腳位由板子固定） |
| 儲存 | TBD（是否用 Sense 擴充板的 SD） | TBD（是否用 Sense 擴充板的 SD） |
| WiFi | STA，192.168.4.13／4213 | STA，192.168.4.14／4214（提議） |
| 與飛控的 CamLink（I2C） | DsMcu ↔ DsCam 的 XIAO ESP32S3；提案為 I2C，飛控側 GPIO8／9，相機側腳位與位址 TBD（`ICamLink.hpp` 現仍是 placeholder） | TBD；相機本身有 WiFi，CamLink 是否還需要待定 |
| 供電 | TBD | TBD |

兩台相機的後續 CamLink／`ICamLink` 都以 XIAO ESP32S3 為目標。XIAO ESP32S3 可考慮使用預設 I2C 接腳 D4（GPIO5，SDA）／D5（GPIO6，SCL）；相機組須確認所選相機擴充板上的接腳是否衝突後再定案。

## 8. TBD／需要 Edward 或各組確認

1. GNSS 裝在下級還是上級（本表先放 DsMcu UART1；若在上級，改用 UsMcu GPIO17／18）。GNSS 天線位置。
2. IMU、氣壓計型號：沿用 ICM-20948、BME680、MPU6050，未經 CAD 確認。
3. 下級是否有 SD 卡（本表在 DsMcu 預留 SPI）。
4. 上級 SD 用 SPI 還是 SDMMC。
5. 電池：AA 是否為鹼性；上級 AAA 每座顆數與串並聯；穩壓模組型式；分壓電阻與比例；欠壓門檻（電源組）。
6. 是否有分離偵測開關、裝在哪一級、常開或常閉（本表兩級各預留 GPIO21）。
7. 箭對架臍帶 UART 與夾持槽、發射架：延後處理（DsMcu 預留 UART2，GPIO47／48）。
8. 上下級 XIAO ESP32S3 相機的 CamLink／`ICamLink` 是否保留、XIAO 側腳位與 I2C 位址；兩台相機的 SD 與串流方式。
9. WiFi 節點 IP／埠是否定案（含新提議的 .14／4214）。
10. MG92B 鎖定／釋放的脈寬與方向；上級開傘 SG90 的開／關角度與方向（伺服組）。
11. 相機板供電來源。
12. 下級開傘指令沒有硬體接收端：是否要在文件或地面顯示上標註（不改 FlightMode）。

## 9. 後續工作包（本次未改程式）

| 組 | 工作 | 檔案 |
|---|---|---|
| 伺服 | 分離舵機改 2×MG92B：`SepChannel` 改 2 路、`SEP_GPIO[3]` 改 2 路並換成 GPIO15／16、拿掉第三路 | `Components/Servo/ServoTypes/ServoTypes.fpp`、`Components/Servo/SepServoDriver/*`、`Components/Servo/ModelCores/*`、`Components/Servo/Pwm/ServoPwmPins.hpp`、`Components/MCU/ActuatorMgr/*`（sepStagger）、`Components/Servo/INTEGRATION.md` |
| 伺服 | 尾翼 SG90 腳位改 GPIO4～7；LEDC 速度模式改成 ESP32-S3 用法 | `Components/Servo/Pwm/ServoPwmPins.hpp`、`Components/Servo/Pwm/PwmOut.cpp`、`Components/Servo/Pwm/README.md` |
| 伺服 | 移除上級雲台；新增上級開傘 SG90 驅動（GPIO4，LEDC ch 0） | `ServoPwmPins.hpp`、`ServoTypes.fpp`、`Deployments/UsMcu/Top/topology.fpp`、`Deployments/UsMcu/README.md`、`Deployments/UsCam/README.md` |
| MCU | ESP32-S3 平台 HAL 與各匯流排驅動，依本表腳位 | `Deployments/*`、各驅動 |
| MCU | 分離開關離散輸入（若有） | 新驅動 |
| 無線 | WiFi 節點表加入 UsCam .14／4214，DsCam 硬體改寫 XIAO ESP32S3；臍帶 UART 只預留 GPIO47／48，延後處理 | `Components/Wireless/WifiDriver/README.md`、`Components/Wireless/UmbilicalLink/*` |
| 無線 | **另開 PR**：移除已全面棄用的 LoRa 驅動、`LINK_PHY=LORA` 建置選項與相關文件；主鏈維持 WiFi，保留 BLE 備用（BLE 共用 `RfDriverCore`，移除前先分離共用部分） | `Components/Wireless/RfDriver/*`、`Components/Wireless/RfDriverSim/*`、`Components/Wireless/BleDriver/*`、`Components/Wireless/WifiDriver/*`、`Deployments/DsMcu/Top/*`、`README.md`、`docs/conventions.md`、`Deployments/DsMcu/README.md` |
| 相機 | UsCam 由 OV7670 改 XIAO ESP32S3 | `Deployments/UsCam/*`、`Components/Camera/Ov7670Driver/*`、`Components/Camera/CamTypes/*` |
| 相機 | DsCam 由 ESP32-CAM（OV2640）改 XIAO ESP32S3 | `Deployments/DsCam/*`、`Components/Camera/DsCam/*`、`Components/Camera/CamTypes/*` |
| 相機 | CamLink／`ICamLink` 改以 XIAO ESP32S3 為目標，確認是否保留，並定 XIAO 側腳位與 I2C 位址 | `Components/Camera/CamLinkPacket.md`、`Components/Camera/DsCam/ICamLink.hpp`、`Components/Camera/DsCam/Esp32Cam.fpp`、`Components/Camera/DsCam/Esp32Cam.cpp`、`Deployments/DsCam/README.md`、`Deployments/UsCam/README.md` |
| 電源 | 電池、分壓、欠壓門檻 | `Components/Power/PowerMonitor/*` |
| 紀錄 | SD 介面與腳位 | `Components/Recorder/SdLogger/*` |
| 環境感測 | DHT22 腳位 GPIO5；IMU／氣壓計 I2C 腳位 GPIO8／9 | `Components/EnvSensing/*` |
| GNSS | GNSS UART1 腳位 GPIO17／18，接進 DsMcu | `Components/Gnss/*`、`Deployments/DsMcu/*` |
| 文件 | 各組 README 仍寫 MG996R ×3、雲台、OV7670、ESP32-CAM 的地方 | 見上列各 README、`Components/MCU/FlightMode/README.md`、`Components/MCU/ActuatorMgr/README.md` |

`ServoPwmPins.hpp` 本次**沒有改**：`SEP_GPIO` 是 3 元素陣列，`SepServoDriver` 以 `kSepChannels = 3` 逐一讀取，改成長度或內容都會牽動分離邏輯；尾翼與雲台常數也由驅動建構子直接載入。留給伺服組在上面的工作包一起改。
