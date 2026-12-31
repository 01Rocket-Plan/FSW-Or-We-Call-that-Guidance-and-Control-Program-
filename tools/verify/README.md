# tools/verify：驗證工具

## M3 這次改了什麼

新增 ESP32-S3 腳位靜態檢查，並接進 `fprime_verify.sh`。每次驗證都會先檢查腳位，再跑這個檢查工具自己的測試，然後才建置 F´。只檢查文字檔，不需要硬體，也不修改任何檔案。本次沒有更改任何腳位值，也沒有動 FlightMode 或狀態機。

| 檔案 | 內容 |
|---|---|
| `check_pinmap.py` | 腳位檢查程式，只用 Python 3 標準函式庫 |
| `esp32s3_constraints.json` | ESP32-S3-WROOM-1-N8R8 的腳位限制，附 ESP32-S3 規格書出處 |
| `test_check_pinmap.py` | 檢查程式本身的 Python unittest 測試 |
| `pinmap_fixtures/` | 上述測試專用的固定範例，不是實際使用的腳位表 |
| `fprime_verify.sh` | 原本的真 F´ 驗證，現在開頭會執行上面的腳位檢查與自我測試 |

## 檢查內容

程式以 `Components/MCU/Platform/Esp32S3Pins.hpp` 為唯一的腳位依據，分別檢查下級 `Ds` 和上級 `Us`。上下級是兩顆不同的 MCU，可以使用相同的 GPIO 號碼。

### 核心錯誤：一律讓檢查失敗

- **平台表自身**：`Ds`／`Us` 裡每個有指定腳位的 `int8_t` 具名常數，必須和 `kAssigned` 完全一致；`kTail`、`kSep` 陣列必須和對應的具名常數一致。
- **不能用的腳**：`kAssigned`（已分配，含預留）和 `kSpare`（備用）不能使用 ESP32-S3 沒有的腳，也不能使用 flash／PSRAM、strapping、USB、UART0 主控台所占用的腳。
- **重複**：同一級的 `kAssigned` 內不能重複，`kSpare` 內也不能重複，兩者不能重疊。
- **電池 ADC**：必須使用 ADC1，而且 ADC 通道號要符合規格書。
- **LEDC**：同一級的 LEDC 通道不能重複，範圍是 0～7；有使用 PWM 的腳必須有對應通道。
- **對照 `docs/hardware/PINMAP.md` §3、§4**：
  - 已分配及預留的 GPIO 集合必須相同，文件不能重複列腳位。
  - 逐項核對每個功能對應哪一隻腳，所以兩隻腳的功能對調也會被抓到。
  - 另外核對文件中的 LEDC 通道、電池 ADC 通道、備用腳和保留腳。
  - 若文件新增了檢查程式不認得的功能名稱，會回報錯誤，需要同步更新 `check_pinmap.py` 的 `FUNCTIONS`。

### 各組檔案交叉核對

| 檔案 | 核對內容 |
|---|---|
| `Components/Servo/Pwm/ServoPwmPins.hpp` | 下級尾翼 `TAIL_GPIO`、分離 `SEP_GPIO` 的順序與數值、GPIO 是否可用；若有上級開傘 `CHUTE_GPIO`，也核對它 |
| `Components/Camera/DsCam/Esp32Cam.fpp` | `I2C_PIN_SDA`、`I2C_PIN_SCL` 是否還是 255／0xFF 佔位值、是否為存在的 GPIO、兩者是否相同 |
| `Components/Camera/DsCam/ICamLink.hpp`（存在時） | 相機側預設腳位是否為佔位值、是否和 `Esp32Cam.fpp` 一致；飛控側 `kFcPinSda`／`kFcPinScl`（存在時）是否和兩級平台 I2C 一致 |
| `Components/Recorder/SdLogger/SdLogger.fpp`（存在且有腳位常數時） | `SdDsMosi`、`SdDsSck`、`SdDsMiso`、`SdDsCs`、`SdUsCs`，以及選用的 `SdUsMosi`、`SdUsSck`、`SdUsMiso`。目前此檔沒有腳位常數，就不核對；一旦有其中一個，前五個都必須存在。同時支援紀錄組的 `SdSpiDsMosiGpio`／`SdSpiDsSckGpio`／`SdSpiDsMisoGpio`／`SdSpiDsCsGpio` 及對應的 `SdSpiUs…Gpio`，出現任一個時八個都必須存在並逐一核對；`Components/Recorder/SdLogger/SdSpiPins.hpp`（存在時）確認兩組腳位引用這些常數 |
| `Components/EnvSensing/Bus/EnvSensingPins.hpp`（存在時，見 PR #94） | 兩級 I2C 控制器編號與 SDA／SCL、上級 DHT22 |
| `Components/Gnss/GnssDriver/GnssPins.hpp`（存在時，見 PR #98） | 兩級 GNSS 的 UART 控制器編號、TX、RX |

相機是另一塊 XIAO ESP32S3 板，相機側腳位不要求和飛控側相同，所以不會直接拿相機側腳位和飛控 I2C 腳位比較。平台限制表是針對 WROOM-1；相機側只檢查 GPIO 是否存在及上述一致性。

伺服和相機的 `Esp32Cam.fpp` 必須存在；其他各組檔案不存在時會略過，方便尚未合併的分支。若在 `Components/` 或 `Deployments/`（測試目錄除外）發現上表以外、檔名以 `Pins.hpp` 結尾的檔案，會回報為未登記的腳位標頭，避免新檔案沒被檢查。

各組常數可以寫整數（十進位或十六進位），也可以引用同檔常數或平台常數，例如 `Mcu::Esp32S3::Ds::kTail1`。這個工具不是完整的 C++ 解析器，不支援運算式、條件編譯或 `#define`；讀不懂的數值會回報，不會略過。

### 一般提醒：兩種模式都不會失敗

SPI2 沒有使用 IO-MUX 預設腳、開發板 J1／J3 排針分配失衡（J1 至少 10 隻且 J3 不超過 2 隻）、I2C SDA 與 SCL 在同一排針上被 strapping 腳隔開、已分配腳用到板載 RGB LED 或 JTAG，以及伺服標頭仍保留已取消的雲台 `GIMBAL_GPIO`。限制表裡還記錄了其他參考資料，不代表每一欄都會產生檢查訊息。

## 用法

```bash
# 單獨檢查腳位（預設：各組檔案的問題只警告）
python3 tools/verify/check_pinmap.py

# 嚴格模式：各組檔案的問題也算錯誤
python3 tools/verify/check_pinmap.py --strict-components

# 只跑檢查工具自己的測試
python3 -B -m unittest discover -s tools/verify -p 'test_check_pinmap.py'

# 完整驗證
bash tools/verify/fprime_verify.sh --ut --run 3
```

| 選項 | 說明 |
|---|---|
| `--repo PATH` | 要檢查的 repo 根目錄；省略時使用這支檢查程式所在的 repo |
| `--constraints PATH` | 限制表 JSON；省略時使用和檢查程式同目錄的 `esp32s3_constraints.json` |
| `--strict-components` | 把各組檔案交叉核對的問題從警告改成錯誤 |
| `-h`、`--help` | 顯示選項說明 |

`fprime_verify.sh` 沒有新增命令列選項，永遠用預設的非嚴格模式執行腳位檢查，且不論有沒有 `--ut` 都會跑檢查工具的自我測試。若設定了 `REPO_ROOT`，這兩步會使用該目錄下的 `tools/verify/`。

| 結束碼 | 意義 |
|---|---|
| 0 | 通過，可能有警告 |
| 1 | 核心錯誤，或嚴格模式下各組檔案有錯 |
| 2 | 平台表、PINMAP 或限制表不存在或無法解析，或命令列參數錯誤 |

腳位檢查或自我測試失敗時，`fprime_verify.sh` 會以非零結束碼停止。

## 目前狀態與嚴格模式計畫

本分支建立在 PR #100 上。目前伺服組的舊 `ServoPwmPins.hpp` 會產生 7 項警告：尾翼和分離腳位與平台表不一致，以及其中 5 個腳位不能用在 ESP32-S3。相機的 `Esp32Cam.fpp` 和 `ICamLink.hpp` 還有各 2 個佔位值，共 4 項警告。這些輸出標示為 `[WARN] [COMP]`；加 `--strict-components` 後會變成 `[COMP-ERROR]`。

等各組修正腳位的 PR 合併後（伺服 #95／#99、環境感測 #94、GNSS #98、相機 #104，以及會加入 SD 腳位常數的紀錄組 PR），先手動執行 `--strict-components`，確認沒有錯誤，再另開一個 PR，把 `fprime_verify.sh` 裡的呼叫改成加上 `--strict-components`，並同步更新本文件。這個切換不會自動發生。
