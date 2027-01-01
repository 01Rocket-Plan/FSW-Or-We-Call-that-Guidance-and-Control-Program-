# Platform（踢狗、迴圈監測、重開機原因、ESP32-S3 腳位表）

- 負責：MCU 組（EdwardWang+Claude）
- 部署：DsMcu、UsMcu
- Base ID：`0x1000`（SilImuFeed `0x1080`）
- 速率：**rg1kHz 的最後一個成員**
- 狀態：v0.1（SIL）＋M1 ESP32-S3 腳位表；PlatformCore 主機測試 2 站 PASS、Esp32S3Pins 主機測試 PASS；F´ v4.4.1 編譯 0 警告

## 一句話
1 kHz 鏈每拍跑完才踢一次狗；鏈上任何元件卡住，這裡就不會被叫到，硬體看門狗就會重開（ESP32）。

## 做什麼
| 功能 | SIL（本 PR） | ESP32（下一個 PR） |
|---|---|---|
| 踢狗 | `LinuxPlatformHal`：只計數 | `esp_task_wdt_reset()` |
| 重開機原因 | 固定 `POWER_ON` | `esp_reset_reason()` → `WATCHDOG`／`BROWNOUT`／`PANIC`… |
| 迴圈間隔 | 兩拍間隔 > `overrun_s`（1.5 ms）記一次超時 | 同左 |

異常重開（WATCHDOG／BROWNOUT／PANIC，`isAbnormalReset()`）會發 `AbnormalReset` 事件。Platform 只回報；拓樸設定階段把 `resetCause()` 交給 FlightMode，由 FlightMode 走 **FM-20 重啟恢復**（舵機回中 → 清過期佇列 → 積分歸零 → 用新值重算；**管線清空後重算，不重設飛行狀態**，Issue #81，見 FlightMode README）。正常 `POWER_ON` 不走恢復。

## 遙測／事件／指令
- 遙測（1 Hz）：`resetReason`、`ticks`、`overruns`、`maxLoopDt_s`
- 事件：`Boot(reason)`、`AbnormalReset(reason)`、`LoopOverrun(dt_s)`（最多 20 次，之後只看遙測）
- 指令：`CLEAR_MAX`

## 參數
| 參數 | 預設 | 用途 |
|---|---:|---|
| `loopPeriod_s` | 0.001 | 名目週期 |
| `overrun_s` | 0.0015 | 超過算超時 |

## ESP32-S3 平台腳位表（M1）

兩級 MCU 都是 **ESP32-S3-WROOM-1-N8R8**（開發板 ESP32-S3-DevKitC-1-N8R8）。腳位以 `docs/hardware/PINMAP.md`（main `fad283e`）§2～§4 為準，**全部集中在 `Esp32S3Pins.hpp` 一個檔**，後續各組驅動應統一引用這裡的具名常數，不要自己寫 GPIO 數字。目前各組仍有各自的腳位定義，見下方「還沒接上的地方」。

### 這次改了什麼
| 檔案 | 改動 |
|---|---|
| `Esp32S3Pins.hpp`（新增） | header-only、純 C++14、不含 ESP-IDF／F´。`Mcu::Esp32S3::Ds`（下級）與 `Mcu::Esp32S3::Us`（上級）兩張 `constexpr` 表；另有保留腳 `kConsoleUart0Tx/Rx`（43／44）、`kUsbDm/Dp`（19／20） |
| `Platform.cpp` | 只多一行 `#include "Esp32S3Pins.hpp"`，讓表內的編譯期檢查跟著 Platform 一起編；踢狗、迴圈監測、重開機原因的程式沒動 |
| `Deployments/DsMcu/Top/CMakeLists.txt`、`Deployments/UsMcu/Top/CMakeLists.txt` | 各自定義 `MCU_ESP32S3_STAGE_DS=1`／`MCU_ESP32S3_STAGE_US=1`（編譯期選級，會傳給連結該 Top 模組的部署）。共用元件不定義這兩個巨集 |
| `Deployments/DsMcu/Top/DsMcuTopology.cpp`、`Deployments/UsMcu/Top/UsMcuTopology.cpp` | 各多 include 腳位表，並用 `static_assert` 確認選到自己那一級的表。拓樸連線、速率群組、初始化順序都沒動 |
| `test/Esp32S3PinsTest.cpp`（新增）、`run_host_tests.sh` | 腳位表主機測試；腳本會以「不選級／選 DsMcu／選 UsMcu」三種方式各編一次、各跑一次 |

沒有新增遙測、事件、指令或參數。FlightMode 完全沒動。

### 怎麼用
- 指定某一級：`Mcu::Esp32S3::Ds::kI2cSda`、`Mcu::Esp32S3::Us::kSdCs`。
- 編譯期選級：include 之前定義 `MCU_ESP32S3_STAGE_DS` 或 `MCU_ESP32S3_STAGE_US`（兩個部署已各自定義），之後用 `Mcu::Esp32S3::Board::kI2cSda`；`kBoardStage` 是選到的級。兩個都定義會 `#error`；都沒定義時 `Board` 不存在（共用元件庫請明確寫 `Ds::`／`Us::`）。
- 該級沒有的功能（例如上級沒有尾翼、下級沒有 DHT22）常數值是 `kNoPin`（-1），可用 `hasPin()` 判斷。

### 表的內容（照抄 PINMAP，未改任何數值）
| 功能 | 常數 | DsMcu | UsMcu |
|---|---|---|---|
| 尾翼 SG90 #1～#4（LEDC ch 0～3） | `kTail1`～`kTail4`、`kTail[]`、`kTailLedcCh[]` | GPIO4、5、6、7 | 無 |
| 分離 MG92B 左／右（LEDC ch 4／5） | `kSepLeft`、`kSepRight`、`kSep[]`、`kSepLedcCh[]` | GPIO15、16 | 無 |
| 上級開傘 SG90（LEDC ch 0） | `kUsChute`、`kUsChuteLedcCh` | 無 | GPIO4 |
| 舵機 LEDC timer／頻率 | `kServoLedcTimer`、`kServoPwmHz` | timer 0、50 Hz | timer 0、50 Hz |
| I2C0 SDA／SCL | `kI2cSda`、`kI2cScl`、`kI2cPort` | GPIO8／9 | GPIO8／9 |
| DHT22（RMT） | `kDht22` | 無 | GPIO5 |
| SD SPI2 MOSI／SCK／MISO／CS | `kSdMosi`、`kSdSck`、`kSdMiso`、`kSdCs`、`kSdSpiHost` | GPIO11／12／13／14 | GPIO11／12／13／10 |
| 電池電壓 ADC（ADC1） | `kBattAdc`、`kBattAdcUnit`、`kBattAdcChannel` | GPIO10（ADC1_CH9） | GPIO1（ADC1_CH0） |
| GNSS UART1 TX／RX | `kGnssUartTx`、`kGnssUartRx`、`kGnssUartPort` | GPIO17／18 | GPIO17／18 |
| 臍帶 UART2 TX／RX（預留，TBD） | `kUmbilicalUartTx`、`kUmbilicalUartRx`、`kUmbilicalUartPort` | GPIO47／48 | 無 |
| 上下級斷線點火聯鎖與分離偵測（上級端，開汲極） | `kUsBreakwire` | 無 | GPIO21 |
| 上下級斷線點火聯鎖（下級端，開汲極） | `kDsBreakwire` | GPIO21 | 無 |
| 備用 | `kSpare[]` | 1、2、38～42 | 2、6、7、14～16、38～42、47、48 |

下級傘沒有作動器（分離時靠脆弱繩扯出），所以表裡沒有下級開傘腳。分離偵測不加開關。上下級之間以單線開汲極斷線相連：UsMcu GPIO21 登記為 `kUsBreakwire`，DsMcu GPIO21 登記為 `kDsBreakwire`，兩級都已從備用腳移除。目前的 `BreakwireDriver`／`DsBreakwireDriver` 仍讀自己的 FPP 參數 `usBreakwireGpio`／`dsBreakwireGpio`（預設 21），尚未改讀本表。

### 編譯期檢查（`static_assert`，表一改錯就編不過）
- 同一級內已分配腳位不重複。
- 已分配腳位不用禁用腳：strapping GPIO0／3／45／46、flash／PSRAM GPIO26～37、USB GPIO19／20、UART0 主控台 GPIO43／44、ESP32-S3 沒有的 GPIO22～25。
- 備用腳不與已分配或保留腳重疊，本身也不是禁用腳。
- 電池 ADC 在 ADC1（ADC2 不能和 WiFi 同時用）。

PINMAP 兩級的分配都沒有用到禁用腳，本次沒有改任何腳位值。

### 還沒接上的地方（其他組，本次沒改）
本檔是後續統一使用的平台腳位表，但目前的驅動還沒有改讀本表。伺服組、環境感測組和 GNSS 組的待合併分支各自定義了腳位表，所以**暫時會有重複的定義**；在後續 PR 把各組改成引用 `Esp32S3Pins.hpp` 之前，這些重複定義必須保持一致。

- 伺服組 `Components/Servo/Pwm/ServoPwmPins.hpp`：PR #95 已改為尾翼 GPIO4～7（LEDC ch 0～3）、分離 GPIO15／16（LEDC ch 4～5），與本表一致；PR #95 仍保留已取消的舊雲台常數（GPIO25／26），待伺服組 S2 移除。合併 #95 之前的 main 仍是舊草案（尾翼 `{25, 26, 27, 14}`、分離 `{32, 33, 13}`）。伺服驅動之後應改讀本表（`Ds::kTail`、`Ds::kSep`、`Us::kUsChute`）。
- 環境感測組 `Components/EnvSensing/Bus/EnvSensingPins.hpp`（PR #94）：兩級 I2C0 為 GPIO8／9，上級 DHT22 為 GPIO5，與本表一致。
- GNSS 組 `Components/Gnss/GnssDriver/GnssPins.hpp`（PR #98）：兩級 UART1 皆為 GPIO17（TX）／GPIO18（RX），與本表一致。
- 本 PR 不加入上述各組腳位表的交叉 `static_assert`，避免本 PR 依賴其他尚未合併的 PR；各組整合或改引用本表時再補上。
- 紀錄、電源、相機之後接實體驅動時，也請引用本表。臍帶 UART2（下級 GPIO47／48）只是預留，本 PR 沒有初始化這些腳位，Linux SIL 也不操作硬體 GPIO。
- ESP32 實體層（`Esp32PlatformHal`、兩級雙核分配、`esp_timer` 基準時鐘、PIL）本 PR 都還沒做，細項見下方「還沒做（下一個 PR：ESP32）」。

## SilImuFeed（SIL 佔位）
每拍送一筆墊上靜置的 `ImuSample`：比力 `(g·cosθ, 0, g·sinθ)（機體 X 指鼻；θ=0 時 (+g,0,0)）`、角速度 0；開機 `readyDelay_s`（0.1 s）後 `valid=true`。
**只是佔位**：EnvSensing 的 `ImuDriverSim` 目前用真 F´ 編不過（`EnvSensingBus.fpp` 沒進任何 CMake 模組，見 issue），修好後 DsMcu SIL 改接它，這個元件刪除。

## 還沒做（下一個 PR：ESP32）
這一段要用 ESP-IDF 編譯兩級韌體，不需要實體板就能先做；實際時序（1 kHz 迴圈會不會超時、WiFi 會不會干擾）要等拿到板子才能量。Linux SIL 裡看到的迴圈超時是模擬環境造成的，不代表實機。

- `Esp32PlatformHal`（task WDT、reset reason）
- 兩級（DsMcu、UsMcu）雙核分配：Core 1 跑 1 kHz 飛控鏈（含上級斷線判讀、舵機）；Core 0 跑 WiFi、遙測和其餘工作，避免 WiFi 重連或封包塞車拖慢飛控
- 用 `esp_timer` 取代 `Svc.LinuxTimer` 當 1 ms 基準時鐘
- PIL：模擬器經 UART 餵量測

## 檔案
| 檔案 | 內容 |
|---|---|
| `PlatformCore.hpp/.cpp` | 踢狗、間隔、重開原因；`IPlatformHal`、`LinuxPlatformHal` |
| `Esp32S3Pins.hpp` | ESP32-S3 腳位表（DsMcu／UsMcu，M1） |
| `Platform.fpp/.hpp/.cpp` | F´ 外殼 |
| `SilImuFeed/` | SIL 佔位 IMU |
| `test/PlatformCoreTest.cpp` | 2 站主機測試 |
| `test/Esp32S3PinsTest.cpp` | 腳位表主機測試（對照 PINMAP、重複、禁用腳、選級） |
