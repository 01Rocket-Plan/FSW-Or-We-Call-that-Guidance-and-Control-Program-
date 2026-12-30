# EnvSensing：ESP32-S3 腳位與匯流排（2026-12-30）

依據 main `fad283e`（PR #93）的 [`docs/hardware/PINMAP.md`](../../docs/hardware/PINMAP.md)。DsMcu（下級）與 UsMcu（上級）都是 ESP32-S3。ICM-20948、BME680、MPU6050、DHT22 的程式在該版 main 上都已存在。

**這次只新增腳位常數並設定 DHT22 的預設腳位。** 原有 main 沒有定義這些實體腳位，也沒有實際初始化 I2C 的程式；DsMcu 與 UsMcu 仍是使用模擬元件的 Linux SIL。新增的 I2C 常數目前沒有任何程式讀取，要等之後的實體匯流排驅動和 ESP32-S3 部署接上才會生效。

`Dht22RmtEsp32` 目前也還沒接進 UsMcu 部署；預設 GPIO5 只會在之後的實體部署建立此後端且未明確指定腳位時使用。

## 腳位與匯流排設定

| 項目 | 原值（main `fad283e`） | 新值 |
|---|---|---|
| DsMcu I2C 埠 | 未定義 | I2C0（埠 0） |
| DsMcu I2C SDA／SCL | 未定義 | GPIO8／GPIO9 |
| UsMcu I2C 埠 | 未定義 | I2C0（埠 0；與下級是兩條各自獨立的匯流排） |
| UsMcu I2C SDA／SCL | 未定義 | GPIO8／GPIO9 |
| UsMcu DHT22 資料腳 | `Dht22RmtEsp32` 建構子必須傳入腳位，沒有預設值 | 建構子預設 GPIO5；RMT TX 與 RX 共用此腳 |
| I2C 時脈 | EnvSensing 未設定 | 未設定（PINMAP 沒有指定 I2C 時脈） |
| DHT22 RMT 時序 | 預設時脈來源、1 MHz（1 tick＝1 µs）；TX 記憶體 48 symbols、RX 64 symbols | 不變 |
| I2C 位址 | DS ICM-20948 `0x69`、DS BME680 `0x77`、US MPU6050 `0x68` | 不變 |

- DsMcu 的 GPIO5 是尾翼舵機，DHT22 只接在 UsMcu。
- 明確傳給 `Dht22RmtEsp32` 建構子的腳位仍會覆蓋預設值。
- `Dht22RmtEsp32.cpp` 未改：RMT TX 維持開汲極與 loop back（資料線需外部上拉），起始低脈衝 1.1 ms。對照 ESP-IDF v5.1 與 v5.4.1 的 RMT 接收程式，RX 的 64 symbols 符合「偶數且不少於每通道大小」的要求；ESP32-S3 每通道 48 symbols，驅動會向上取整使用 2 個通道的記憶體（96 symbols）。
- 已搜尋 EnvSensing 內舊腳位與舊平台的假設，沒有發現與 PINMAP 衝突的實體腳位。`UsDht22/Dht22Core.hpp` 與 `UsDht22/UsDht22.hpp` 的註解已由泛稱「ESP32」改為「UsMcu ESP32-S3」。`UsDht22/UsDht22.fpp` 的註解仍泛稱「ESP32」，因為本次不修改任何 FPP 檔；該註解沒有指定不相容的設定。
- BME680 與 DHT22 都已在 main 上，沒有合併其他分支。

## I2C 位址檢查

| 匯流排 | 環境感測器預設位址 | 同一匯流排上的其他裝置 |
|---|---|---|
| DsMcu I2C0 | ICM-20948 `0x69`、BME680 `0x77` | CamLink（DsCam），位址未定 |
| UsMcu I2C0 | MPU6050 `0x68` | CamLink（UsCam），位址未定 |

感測器預設位址之間沒有衝突：兩級是分開的匯流排，下級的 `0x69` 與 `0x77` 也不同。DHT22 不使用 I2C。兩級的 CamLink 位址都還沒定，之後選定時下級須避開 `0x69`、`0x77`，上級須避開 `0x68`，在此之前不能確認整條匯流排完全沒有衝突。若之後改了感測器參數位址，也要重新檢查。

## FPP 宣告的硬體型號

本次沒有修改任何 FPP 檔；埠、遙測、ID 與 `RocketTypes` 都不變。

| FPP 檔 | FPP 寫明的型號 |
|---|---|
| `ImuDriver/ImuDriver.fpp` | `ImuDriver`：DS **ICM-20948**（單顆）。註解另提到 **ICM-20648** 只是替代料，保留在另一分支，不在 main |
| `BaroDriver/BaroDriver.fpp` | `BaroDriver`：DS **BME680** |
| `UsMpu6050/UsMpu6050.fpp` | `UsMpu6050`：US **MPU6050** |
| `UsDht22/UsDht22.fpp` | `UsDht22`：US **DHT22** |

各檔的 Sim 元件對應上述驅動。`Bus/EnvSensingBus.fpp` 只定義抽象匯流排埠，沒有宣告硬體型號。FPP 沒有宣告 LSM6DSO，也沒有宣告 MCU 型號；ESP32-S3 寫在本次的 C++ 常數與文件中。

## 本次變更的檔案（共 10 個）

路徑相對於 repo 根目錄。

| 檔案 | 變更 |
|---|---|
| `Components/EnvSensing/Bus/EnvSensingPins.hpp` | 新增：兩級 I2C0 埠號、GPIO8／GPIO9、上級 DHT22 GPIO5 常數 |
| `Components/EnvSensing/UsDht22/Dht22RmtEsp32.hpp` | 引入上述常數；建構子增加預設腳位 GPIO5；註解改為 UsMcu ESP32-S3 並註明腳位依據 |
| `Components/EnvSensing/UsDht22/CMakeLists.txt` | `MOD_DEPS` 由未設定改為 `Components_EnvSensing_Bus`，以引入上述常數檔 |
| `Components/EnvSensing/README.md` | 新增：本文件 |
| `Components/EnvSensing/ImuDriver/README.md` | 新增 ESP32-S3 腳位說明（DS ICM-20948） |
| `Components/EnvSensing/BaroDriver/README.md` | 新增 ESP32-S3 腳位說明（DS BME680）；原有的狀態描述未改 |
| `Components/EnvSensing/UsMpu6050/README.md` | 新增 ESP32-S3 腳位說明（US MPU6050） |
| `Components/EnvSensing/UsDht22/README.md` | 新增 ESP32-S3 腳位說明；RMT 後端描述由 ESP32 改為 ESP32-S3 |
| `Components/EnvSensing/UsDht22/Dht22Core.hpp` | 僅修改註解：ESP32 → UsMcu ESP32-S3 |
| `Components/EnvSensing/UsDht22/UsDht22.hpp` | 僅修改註解：ESP32 → UsMcu ESP32-S3 |

未修改 `Deployments/`：DsMcu 與 UsMcu 目前沒有環境感測的實體腳位或匯流排設定可改。

## 驗證

以下是環境感測組在修改上述兩處 C++ 註解之前，於 repo 根目錄執行的自測：

| 指令 | 結果 |
|---|---|
| `./Components/EnvSensing/host_test/run_all.sh` | 通過：fpp-check 通過，1 支主機測試程式 `ALL_HOST_TESTS_PASSED`；0 warning |
| `./Components/EnvSensing/run_host_tests.sh` | 通過：BME680、DHT22、MPU6050 Sim，共 3 支主機測試程式通過，0 支失敗；0 warning |
| `FPRIME_FRAMEWORK=/tmp/fprime-v4.4.1 WORK=/tmp/fz_fprime_verify bash tools/verify/fprime_verify.sh Components/EnvSensing/Bus Components/EnvSensing/ImuDriver Components/EnvSensing/BaroDriver Components/EnvSensing/UsMpu6050 Components/EnvSensing/UsDht22` | 真 F´ v4.4.1 建置通過：200 個 target，0 warning |
| 本機暫存的額外測試（未提交；編譯同樣的 `Dht22RmtEsp32.cpp`，ESP-IDF 部分以假的介面代替） | 21 項檢查全部通過，0 項失敗，0 warning：腳位常數、預設 I2C 位址、DHT22 預設 GPIO5、明確指定腳位、RMT 設定 |

既有的四支主機測試只輸出整體通過與否，沒有輸出個別檢查項的數量。F´ 建置是主機版，不會編譯 ESP32 專用的 RMT 程式，也不會讀取新增的常數檔；這些由上述暫存測試涵蓋。

### 首席複驗

首席在上述兩處 C++ 註解修改後，重新執行兩支主機測試腳本，共 4 支主機測試通過、0 warning。另外執行完整驗證：

`bash tools/verify/fprime_verify.sh --ut --run 3`

結果：F´ v4.4.1 整個 repo 266 個 target 建置成功，編譯 0 warning；F´ 單元測試 12/12 通過；DsCam、DsMcu、PadMcu、UsCam、UsMcu 共 5 個 SIL 各執行 3 秒正常。單元測試的 CMake 設定階段有 F´ 框架本身的 4 則提示／警告（3 則 GoogleTest 棄用警告，1 則 FileWorkerTestNominal 實作警告）。

## 未驗證

- 沒有做任何實機測試。
- 沒有用 ESP-IDF 交叉編譯 ESP32-S3 韌體。
- 還沒實作實體 I2C 匯流排，也還沒把真實感測器接進 DsMcu／UsMcu 部署；兩級 CamLink 位址仍未定。
