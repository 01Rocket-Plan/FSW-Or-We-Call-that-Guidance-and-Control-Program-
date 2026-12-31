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
| 上級降落傘 | **1×SG90**，轉 90°；**依計時器**執行。舵機轉開後，上蓋由右下往左上翻，連帶把左邊的舌片扯掉；彈簧把上級的上半部頂出去，同時以拉出下級傘的相同方式把上級傘拉出。最後上級的兩段靠繩子吊在一起安全返回 | 機構詳見 §1.1；目前 repo 沒有上級開傘驅動元件 |
| 上級雲台 | **取消**（遙測畫面不可行，也塞不下） | 舊軟體的 2×SG90 雲台（`gimbalServoDriver` 0x3200）**過時** |
| GNSS | **上下級都裝**：正式 PCB 上，DsMcu 與 UsMcu 各有一顆 GNSS 晶片，皆接 UART1 GPIO17（TX）／GPIO18（RX）。先沿用 repo 既有設計（TEL0157，`GnssDriver` 0x5000） | 兩級是否都用目前較昂貴的 TEL0157 尚未決定，各級型號待 Edward 決定（§8） |
| IMU／氣壓計 | 採用：DS ICM-20948（I2C）、DS BME680（I2C）、US MPU6050（I2C） | 已確認沿用 |
| DHT | 上級 MCU 板含 DHT（repo 設計為 DHT22，單線） | |
| SD 紀錄 | **上下級都有 SD 卡**，兩級都用 **SPI2** | 卡：Micro SDHC UHS-I 16GB（既有定案）。選 SPI 的原因：相容現有 `SdLogger` 的介面抽象、接線比 SDMMC 簡單，頻寬足以應付飛行資料紀錄 |
| 下級相機 DsCam | **XIAO ESP32S3**（相機），尾端外掛相機盒 | DsCam 部署仍假設 ESP32-CAM（OV2640），**待相機組改** |
| 上級相機 UsCam | **XIAO ESP32S3**（相機），上級底部相機盒，鏡頭朝下 | 舊軟體寫 OV7670，**過時** |
| WiFi | **WiFi 主鏈**；四個 ESP32 節點都連 WiFi：DsMcu、UsMcu、DsCam、UsCam | 見 §6 |
| 電源 | 下級 **4×AA**（應為鹼性，未確認）；上級 **4×AAA 串聯**：左右兩個 AAA 電池座，每座 2 顆，兩座串聯；電壓尚未計算；可加小型穩壓模組 | 見 §5 |
| 箭對架 UART（臍帶）與夾持槽 | **延後處理**（TBD） | DsMcu 預留 UART2：GPIO47／48 |
| 發射架 | **延後處理** | TBD |
| 分離偵測／點火互鎖 | **單線開汲極斷線互鎖**：`UsMcu GPIO21 ↔ DsMcu GPIO21` ＋ 兩級共地（兩條線分離時一起扯斷），各掛外部 10 kΩ 上拉到 3.3 V | 架上由 US 送 10 Hz 心跳讓 DS 控管 `RocketStatus.ready`；離台後 DS 拉低供 US 偵測分離 |
| LoRa | **全面棄用** | 日後若需要長距離鏈路，優先考慮藍牙或 nRF（法規考量）；BLE 保留為現有備用選項 |

### 1.1 降落傘展開機構

- **下級**：下級傘塞在傘艙，由可斷的脆弱繩連接上級；級間分離時，脆弱繩把下級傘扯出，同時斷開。下級沒有開傘作動器。
- **上級**：
  1. UsMcu 依計時器驅動上級開傘 SG90（GPIO4，LEDC ch 0）。
  2. 舵機轉開後，上蓋由右下往左上翻，連帶把左邊的舌片扯掉。
  3. 彈簧把上級的上半部頂出去，同時以拉出下級傘的相同方式拉出上級傘。
  4. 最後上級的兩段靠繩子吊在一起安全返回。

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
| 8 | I2C0 SDA：ICM-20948（0x69）、BME680（0x77）、CamLink（DsCam 的 XIAO ESP32S3，位址 TBD） | I2C0 | 雙向 | 分配；CamLink 確定用 I2C |
| 9 | I2C0 SCL | I2C0 | 輸出 | 分配 |
| 17 | GNSS UART1 TX → GNSS RX | UART1 | 輸出 | 分配 |
| 18 | GNSS UART1 RX ← GNSS TX | UART1 | 輸入 | 分配 |
| 10 | 電池電壓 ADC（ADC1_CH9），經分壓 | ADC1 | 類比輸入 | 分配；分壓比 TBD（電源組） |
| 47 | 臍帶 UART2 TX（箭→架） | UART2 | 輸出 | **預留，TBD**（延後處理） |
| 48 | 臍帶 UART2 RX（架→箭） | UART2 | 輸入 | **預留，TBD**（延後處理） |
| 11 | SD SPI MOSI | SPI2 | 輸出 | 分配 |
| 12 | SD SPI SCK | SPI2 | 輸出 | 分配 |
| 13 | SD SPI MISO | SPI2 | 輸入 | 分配 |
| 14 | SD SPI CS | SPI2 | 輸出 | 分配 |
| 43、44 | UART0 主控台 | UART0 | — | 保留 |
| 19、20 | USB | — | — | 保留 |
| 21 | 上下級斷線點火互鎖（↔ UsMcu GPIO21，外部 10 kΩ 上拉到 3.3 V ＋ 共地） | GPIO（開汲極） | 雙向 | 分配（`dsBreakwireGpio`） |
| 1、2、38～42 | 未分配 | — | — | 備用 |

尾翼編號 TAIL_1..4 對應實體哪一片尾翼，沿用 Controller 的分配（1／3 片管俯仰、2／4 片管偏航），安裝方向由 ActuatorMgr 的 `dir` 參數處理。

## 4. UsMcu（上級，ESP32-S3-WROOM-1-N8R8）腳位表

| GPIO | 功能 | 週邊 | 方向 | 狀態 |
|---|---|---|---|---|
| 4 | 上級開傘 SG90 | LEDC ch 0，timer 0，50 Hz | 輸出 | 分配（驅動元件尚未有） |
| 8 | I2C0 SDA：MPU6050（0x68）、CamLink（UsCam 的 XIAO ESP32S3，位址 TBD） | I2C0 | 雙向 | 分配 |
| 9 | I2C0 SCL | I2C0 | 輸出 | 分配 |
| 5 | DHT22 資料線 | RMT（單線） | 雙向 | 分配 |
| 11 | SD SPI MOSI | SPI2 | 輸出 | 分配 |
| 12 | SD SPI SCK | SPI2 | 輸出 | 分配 |
| 13 | SD SPI MISO | SPI2 | 輸入 | 分配 |
| 10 | SD SPI CS | SPI2 | 輸出 | 分配 |
| 1 | 電池電壓 ADC（ADC1_CH0），經分壓 | ADC1 | 類比輸入 | 分配；分壓比 TBD |
| 17 | GNSS UART1 TX → GNSS RX | UART1 | 輸出 | 分配 |
| 18 | GNSS UART1 RX ← GNSS TX | UART1 | 輸入 | 分配 |
| 43、44 | UART0 主控台 | UART0 | — | 保留 |
| 19、20 | USB | — | — | 保留 |
| 21 | 上下級斷線點火互鎖與分離偵測（↔ DsMcu GPIO21，外部 10 kΩ 上拉到 3.3 V ＋ 共地） | GPIO（開汲極） | 雙向 | 分配（`usBreakwireGpio`） |
| 2、6、7、14～16、38～42、47、48 | 未分配 | — | — | 備用 |

上級雲台取消，所以 UsMcu 沒有雲台 PWM。

## 5. 電源軌草圖（門檻 TBD，交電源組）

```
下級（DsMcu）                                  上級（UsMcu）
4×AA（應為鹼性，未確認）                        4×AAA 串聯（2 座 × 每座 2 顆，兩座串聯）
   │                                              │
   ├──────────────► BATT_MAIN ──分壓──► GPIO10 (ADC1_CH9)
   │                                              ├────► BATT_MAIN ──分壓──► GPIO1 (ADC1_CH0)
   ├──► 穩壓 A（小型模組，型式 TBD）──► 3V3 邏輯：ESP32-S3、IMU、氣壓計、GNSS、SD
   │                                              ├──► 穩壓 A（TBD）──► 3V3 邏輯：ESP32-S3、MPU6050、DHT、SD
   └──► 穩壓 B（TBD；SG90／MG92B 供電）──► 舵機電源：4×SG90、2×MG92B
                                                  └──► 穩壓 B（TBD）──► 舵機電源：開傘 SG90

兩級的相機電源（各自由該級供電系統提供，電壓／支路 TBD）：
  DsMcu 所在下級供電系統 ──電源線──► DsCam（XIAO ESP32S3）
  UsMcu 所在上級供電系統 ──電源線──► UsCam（XIAO ESP32S3）

分壓（兩級相同接法）：
  BATT_MAIN ──[ R1 ]──┬──[ R2 ]── GND
                      └──► ADC1 腳（並聯 100 nF 到 GND，建議）
  V_adc = V_batt × R2 / (R1 + R2)；須保證電池最高電壓時 V_adc ≤ 3.3 V（ADC 衰減設定由電源組定）
  PowerMonitor 參數 DIVIDER_BATT_MAIN = (R1 + R2) / R2
```

- 上級為 4×AAA 串聯（每座 2 顆，左右兩座串聯）。若為鹼性電池，全新時下級 4×AA 與上級 4×AAA 都約 6 V，放電後會下降；舵機供電的電壓範圍要由電源組確認，必要時用升降壓模組。這裡不給數字結論。
- `PowerMonitor` 監看 BATT_MAIN／SERVO_5V／LOGIC_3V3 三軌；本表只分配 BATT_MAIN 的 ADC 腳。SERVO_5V、LOGIC_3V3 是否另外量測、用哪一腳：TBD（備用腳見 §3、§4）。
- 欠壓門檻（UV_WARN／UV_SHED／UV_CRITICAL）、分壓電阻值、穩壓模組型號：**全部 TBD，交電源組**。
- 兩塊相機板（上下級皆為 XIAO ESP32S3）**由各自所在級的供電系統供電**：每級從該級供電系統拉一條電源線，向下插到相機板上（§7）。接到哪一條電源軌、電壓多少，由電源組配合相機板決定。

## 6. WiFi 節點表（4 節點）

地面站是 AP，預設 `192.168.4.1`；各節點是 STA，用固定靜態 IP，各自送到地面站不同的 UDP 埠（見 `Components/Wireless/WifiDriver/README.md`）。

| 節點 | 部署 | 硬體 | 靜態 IP | 地面 UDP 埠 | 狀態 |
|---|---|---|---|---|---|
| 地面站 | — | AP（路由器／手機熱點／筆電熱點） | 192.168.4.1 | — | 既有 |
| 下級飛控 | `DsMcu` | ESP32-S3 | 192.168.4.11 | 4211 | 既有（採用） |
| 上級飛控 | `UsMcu` | ESP32-S3 | 192.168.4.12 | 4212 | 既有（採用） |
| 下級相機 | `DsCam` | XIAO ESP32S3 | 192.168.4.13 | 4213 | 既有（採用） |
| 上級相機 | `UsCam` | XIAO ESP32S3 | **192.168.4.14** | **4214** | 已採用（與現有節點的 IP、埠無衝突） |

- 若地面 AP 不是 192.168.4.x 網段（例如手機熱點），所有 IP 要一起改成該網段；IP 都是參數。
- **主鏈是 WiFi。LoRa 全面棄用。** BLE（`BleDriver`）保留為現有備用選項。日後若需要長距離鏈路，優先考慮藍牙或 nRF（法規考量）。現有 LoRa 驅動與 `LINK_PHY=LORA` 建置選項由無線組另開 PR 移除（§9），本次不刪除程式。

## 7. 相機節點介面

上下級相機都是 **XIAO ESP32S3**。現有軟體：DsCam 部署仍假設 ESP32-CAM（OV2640），UsCam 部署仍假設 OV7670，兩者都待相機組改為 XIAO ESP32S3。

| 介面 | DsCam（XIAO ESP32S3，尾端外掛） | UsCam（XIAO ESP32S3，上級底部朝下） |
|---|---|---|
| 影像感測器 | XIAO ESP32S3 Sense 相機（腳位由板子固定） | XIAO ESP32S3 Sense 相機（腳位由板子固定） |
| 儲存 | 相機板以接線連到腳位，連接 MCU 與 SD 卡 | 同下級：相機板以接線連到腳位，連接 MCU 與 SD 卡 |
| WiFi | STA，192.168.4.13／4213 | STA，192.168.4.14／4214 |
| 與飛控的 CamLink（I2C） | DsMcu ↔ DsCam；**採用 I2C**，飛控側 GPIO8（SDA）／GPIO9（SCL），相機側腳位與位址 TBD（`ICamLink.hpp` 現仍是 placeholder） | UsMcu ↔ UsCam；**採用 I2C**，飛控側 GPIO8（SDA）／GPIO9（SCL），相機側腳位與位址 TBD |
| 供電 | 下級供電系統，一條電源線向下插到相機板 | 上級供電系統，一條電源線向下插到相機板 |

上下級相機目前都規劃以**導線接到相機板上的腳位**：訊號線連接該級 MCU 與 SD 卡，另有一條電源線從該級供電系統向下接到相機板。SD 卡與相機、MCU 之間的實際接法由相機組和紀錄組確認。

兩台相機的 CamLink 都確定使用 **I2C**。CamLink／`ICamLink` 都以 XIAO ESP32S3 為目標。XIAO ESP32S3 可考慮使用預設 I2C 接腳 D4（GPIO5，SDA）／D5（GPIO6，SCL）；相機組須確認所選相機擴充板上的接腳是否衝突後再定案。

## 8. TBD／需要 Edward 或各組確認

1. 各級 GNSS 型號：上下級正式 PCB 都有 GNSS，先沿用 TEL0157；兩級是否都用 TEL0157 待 Edward 決定。GNSS 天線位置。
2. 電池：AA／AAA 的電池種類（應為鹼性，未確認）；穩壓模組型式；分壓電阻與比例；欠壓門檻；相機供電支路的電源軌與電壓（電源組）。
3. 箭對架臍帶 UART 與夾持槽、發射架：延後處理（DsMcu 預留 UART2，GPIO47／48）。
4. 上下級 XIAO ESP32S3 相機的 CamLink 已定為 I2C；XIAO 側腳位與 I2C 位址、相機與 SD 卡的具體接線、串流方式仍待相機組確認。
5. MG92B 鎖定／釋放的脈寬與方向；上級開傘 SG90 的開／關角度與方向（伺服組）。
6. 下級開傘指令沒有硬體接收端：是否要在文件或地面顯示上標註（不改 FlightMode）。

## 9. 後續工作包（本次未改程式）

| 組 | 工作 | 檔案 |
|---|---|---|
| 伺服 | 分離舵機改 2×MG92B：`SepChannel` 改 2 路、`SEP_GPIO[3]` 改 2 路並換成 GPIO15／16、拿掉第三路 | `Components/Servo/ServoTypes/ServoTypes.fpp`、`Components/Servo/SepServoDriver/*`、`Components/Servo/ModelCores/*`、`Components/Servo/Pwm/ServoPwmPins.hpp`、`Components/MCU/ActuatorMgr/*`（sepStagger）、`Components/Servo/INTEGRATION.md` |
| 伺服 | 尾翼 SG90 腳位改 GPIO4～7；LEDC 速度模式改成 ESP32-S3 用法 | `Components/Servo/Pwm/ServoPwmPins.hpp`、`Components/Servo/Pwm/PwmOut.cpp`、`Components/Servo/Pwm/README.md` |
| 伺服 | 移除上級雲台；新增上級開傘 SG90 驅動（GPIO4，LEDC ch 0） | `ServoPwmPins.hpp`、`ServoTypes.fpp`、`Deployments/UsMcu/Top/topology.fpp`、`Deployments/UsMcu/README.md`、`Deployments/UsCam/README.md` |
| MCU | ESP32-S3 平台 HAL 與各匯流排驅動，依本表腳位 | `Deployments/*`、各驅動 |
| 無線 | WiFi 節點表加入 UsCam .14／4214，DsCam 硬體改寫 XIAO ESP32S3；臍帶 UART 只預留 GPIO47／48，延後處理 | `Components/Wireless/WifiDriver/README.md`、`Components/Wireless/UmbilicalLink/*` |
| 無線 | **另開 PR**：移除已全面棄用的 LoRa 驅動、`LINK_PHY=LORA` 建置選項與相關文件；主鏈維持 WiFi，保留 BLE 備用（BLE 共用 `RfDriverCore`，移除前先分離共用部分） | `Components/Wireless/RfDriver/*`、`Components/Wireless/RfDriverSim/*`、`Components/Wireless/BleDriver/*`、`Components/Wireless/WifiDriver/*`、`Deployments/DsMcu/Top/*`、`README.md`、`docs/conventions.md`、`Deployments/DsMcu/README.md` |
| 相機 | UsCam 由 OV7670 改 XIAO ESP32S3 | `Deployments/UsCam/*`、`Components/Camera/Ov7670Driver/*`、`Components/Camera/CamTypes/*` |
| 相機 | DsCam 由 ESP32-CAM（OV2640）改 XIAO ESP32S3 | `Deployments/DsCam/*`、`Components/Camera/DsCam/*`、`Components/Camera/CamTypes/*` |
| 相機 | CamLink／`ICamLink` 採用已確認的 I2C，以兩級的 XIAO ESP32S3 為目標，定 XIAO 側腳位與 I2C 位址 | `Components/Camera/CamLinkPacket.md`、`Components/Camera/DsCam/ICamLink.hpp`、`Components/Camera/DsCam/Esp32Cam.fpp`、`Components/Camera/DsCam/Esp32Cam.cpp`、`Deployments/DsCam/README.md`、`Deployments/UsCam/README.md` |
| 電源 | 下級 4×AA、上級 4×AAA 串聯、相機供電支路、分壓、欠壓門檻 | `Components/Power/PowerMonitor/*` |
| 紀錄 | 上下級 SD 皆用 SPI，接進 DsMcu 與 UsMcu | `Components/Recorder/SdLogger/*` |
| 環境感測 | DHT22 腳位 GPIO5；IMU／氣壓計 I2C 腳位 GPIO8／9 | `Components/EnvSensing/*` |
| GNSS | 上下級 GNSS 皆用 UART1 GPIO17／18，先沿用 TEL0157，分別接進 DsMcu 與 UsMcu | `Components/Gnss/*`、`Deployments/DsMcu/*`、`Deployments/UsMcu/*` |
| 文件 | 各組 README 仍寫 MG996R ×3、雲台、OV7670、ESP32-CAM 的地方 | 見上列各 README、`Components/MCU/FlightMode/README.md`、`Components/MCU/ActuatorMgr/README.md` |

`ServoPwmPins.hpp` 本次**沒有改**：`SEP_GPIO` 是 3 元素陣列，`SepServoDriver` 以 `kSepChannels = 3` 逐一讀取，改成長度或內容都會牽動分離邏輯；尾翼與雲台常數也由驅動建構子直接載入。留給伺服組在上面的工作包一起改。
