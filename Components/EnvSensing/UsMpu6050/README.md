# UsMpu6050（US）

- **範圍：** MPU6050；僅 SdLogger；感測器原生軸
- **Base ID：** `0x4200`；Sim `UsMpu6050Sim` = `0x4280`
- **FPP module：** `Components`
- **核心：** `mpu6050_core.c`；F´ 外殼 `UsMpu6050.cpp`／`UsMpu6050Sim.cpp`
- **單測：** `../host_test/`
- **Sim 真值：** `MpuSimDevice::setTruth(accel_raw[3], gyro_raw[3])` 餵入原生軸原始 ADC；host 測試 `test/MpuSimDeviceHostTest.cpp`

## ESP32-S3 腳位（2026-12-30）

- UsMcu（ESP32-S3）I2C0，GPIO8＝SDA、GPIO9＝SCL；MPU6050 預設位址 `0x68`（未改）。這是上級自己的匯流排，與下級分開。
- 本次新增上述 I2C 常數，但尚未接到實際 I2C 驅動；目前兩級部署仍是 Linux SIL。尚未做實機測試。
- 依據 `docs/hardware/PINMAP.md`（main `fad283e`）。完整變更、FPP 硬體型號與驗證結果見 [環境感測 README](../README.md)。

## stuck 判定修正（2027-01-01）

### 舊規則
- 在 READY 狀態，每一拍把換算後的加速度 3 軸、陀螺儀 3 軸（浮點數）和上一拍比較。
- 連續 `stuckN`（預設 50）次完全相同，就進入 `FAULT_STUCK`（reason=3），而且之後不會恢復。
- 溫度沒有列入比較。

### 為什麼靜置會誤判
- SIL 的 `MpuSimDevice` 靜置時每次都輸出完全相同的值（accel Z＝2048、gyro＝0、溫度＝0），所以約 0.5 s 後就會被判成卡死，UsMcu SIL 會出現 `UsMpu6050Sim FAULT reason=3`。
- 舊規則只看加速度和陀螺儀。如果真實晶片在靜置、雜訊很小時剛好這 6 軸都不變，但溫度其實有在變，也會被誤判。
- 上級架上自檢會把 MPU 故障當成禁止發射，所以這個誤判必須修掉。

### 新規則
- 比較對象改成從 `0x3B` 開始的整塊 14 bytes 原始資料：加速度 XYZ（6 bytes）、溫度（2 bytes）、陀螺儀 XYZ（6 bytes），直接比原始 LSB。只要其中任何一個 byte 不同，就不算重複，重複計數歸零。
- 連續重複次數達到 `stuckN`（預設 50）時，先讀一次 WHO_AM_I（`0x75`）確認：
  - 讀到 `0x68`：進入 `FAULT_STUCK`（reason=3），`stuckCount` 加 1。
  - WHO_AM_I 讀取失敗：不判 STUCK，計入匯流排錯誤；累計達 `busErrThreshold`（預設 5）進入 `FAULT_BUS`（reason=2）。
  - WHO_AM_I 值不是 `0x68`：不判 STUCK，計入 WHO_AM_I 失敗；累計達 `whoamiFailThreshold`（預設 3）進入 `FAULT_WHOAMI`（reason=1）。
- 取樣率：UsMcu 的 `rg100Hz`，每拍 10 ms。`stuckN`＝50 代表 50 次重複，也就是連續 51 筆相同，從凍結開始約 0.51 s 判定（host 測試實測 51 拍）。
- 注意：如果真實晶片靜置時整塊 14 bytes（含溫度）連續 51 筆都完全相同，仍會被判成 STUCK。這是刻意保留的，因為完全凍結本來就是要抓的情況。

### 真的斷線或卡死怎麼抓、多快
- 斷線或 I2C 讀取失敗：資料讀取失敗累計 5 次進入 `FAULT_BUS`，100 Hz 下約 0.05 s。這和原本相同。
- 輸出完全凍結但晶片還回應：整塊原始資料連續相同，約 0.51 s 進入 `FAULT_STUCK`。
- 資料凍結而且 WHO_AM_I 讀回錯誤：約 0.53 s 進入 `FAULT_WHOAMI`（host 測試實測 53 拍）。

### 恢復行為
- 只有 `FAULT_STUCK` 可以恢復。在 `FAULT_STUCK` 期間每一拍繼續讀原始資料：
  - 連續 10 筆都和上一筆不同，而且 WHO_AM_I 讀回 `0x68`，就回到 READY，之後重新輸出有效樣本。100 Hz 下約 0.10 s（host 測試實測 10 拍）。
  - 只跳一次又停在新的固定值，不算恢復，維持 `FAULT_STUCK`。
  - 資料有變但 WHO_AM_I 不符：不恢復；WHO_AM_I 失敗累計達 3 次改為 `FAULT_WHOAMI`。
  - 期間資料讀取失敗累計達 5 次：改為 `FAULT_BUS`。
- `FAULT_BUS`、`FAULT_WHOAMI`、`FAULT_SELFTEST` 維持原本設計，不會恢復。
- 恢復常數 10 寫在 `mpu6050_core.c`（`MPU_STUCK_RECOVER_N`），不是 FPP 參數。
- 沒有新增事件、遙測、參數或埠；ID、故障原因代碼、RocketTypes 介面都不變。事件仍只在狀態改變時記錄，所以恢復時會再記一次 `EnterReady`（Sim 為 `UsMpu6050Sim READY`）。

### Sim 的改變
- `MpuSimDevice` 預設在靜置輸出上疊加決定性的微小 LSB 雜訊：加速度各軸 ±1 LSB、陀螺儀各軸 ±2 LSB、溫度 ±3 LSB。`setTruth` 設定的真值本身不變，`getTruth` 回傳的仍是真值。
- 新增 `setFrozen(true)`：輸出完全不變的區塊，用來模擬卡死。新增 `setNoise(false)`：關掉雜訊，回到舊的完全固定輸出。
- 驅動的修正不依賴 Sim 的雜訊：判斷只看讀回來的原始資料。

### 變更檔案
| 檔案 | 變更 |
|---|---|
| `mpu6050_core.c` | stuck 改比整塊 14 bytes 原始資料（含溫度）；判定前用 WHO_AM_I 確認；`FAULT_STUCK` 可恢復 |
| `MpuSimDevice.hpp` | 靜置加微小 LSB 雜訊；新增 `setFrozen`、`setNoise` |
| `test/Mpu6050StuckHostTest.cpp` | 新增 stuck 測試 |
| `test/MpuSimDeviceHostTest.cpp` | 檢查精確暫存器值的三個測試先呼叫 `setNoise(false)`，其餘不變 |
| `../run_host_tests.sh` | 加入新測試 |
| `README.md` | 本節 |

### 測試結果
- `bash Components/EnvSensing/host_test/run_all.sh`：fpp-check OK，`ALL_HOST_TESTS_PASSED`。
- `bash Components/EnvSensing/run_host_tests.sh`：BaroHostTest、Dht22HostTest、MpuSimDeviceHostTest、Mpu6050StuckHostTest 共 4 支通過，0 支失敗。
- 新測試 `Mpu6050StuckHostTest`：57 項檢查全部通過，涵蓋：
  1. 靜置加 Sim 預設雜訊，跑 60 s：維持 READY，stuckCount＝0。
  2. 只有一軸 1 LSB 交替跳動（加速度、陀螺儀各軸都試），或加速度和陀螺儀不變、只有溫度變動，各跑 30 s：維持 READY。
  3. 整塊凍結（假匯流排，以及 `setFrozen(true)` 的 Sim）：51 拍後 `FAULT_STUCK`，繼續凍結 10 s 仍維持。
  4. 匯流排失敗：5 拍後 `FAULT_BUS`，之後恢復通訊也不回 READY。WHO_AM_I 不符：`FAULT_WHOAMI`。凍結加 WHO_AM_I 不符：53 拍後 `FAULT_WHOAMI`。
  5. 恢復：STUCK 後資料重新變動，10 拍後回 READY；再次凍結會再次偵測；資料變動但 WHO_AM_I 不符不恢復；STUCK 期間斷線轉為 `FAULT_BUS` 且不恢復；只跳一次不算恢復。
- 真 F´ v4.4.1：`fprime_verify.sh Components/EnvSensing/UsMpu6050 Components/EnvSensing/Bus Components/EnvSensing/ImuDriver` 建置通過，198 個 target，0 warning。
- 全 repo `fprime_verify.sh --run 4`：266 個 target，0 warning。UsMcu SIL 跑 4 s，只看到 `UsMpu6050Sim READY`，沒有出現 `FAULT reason=3`。

### 沒有驗證的部分
- 沒有上真實 MPU6050 測試。真實晶片靜置時的 LSB 雜訊大小沒有實測。
- 上級架上自檢和點火阻擋的整合行為沒有在這裡測。之後的點火聯鎖（上級架上自檢經兩級之間的斷線把禁止發射送到下級、撤掉準備好訊號）會依賴這個修正：如果靜置誤判還在，每次發射都會被擋下。
- `Deployments/UsMcu/README.md` 原本寫 SIL 靜置約 0.5 s 後會進 `FAULT_STUCK`，已由首席工程師在同一個 PR 的另一個 commit 改成符合新行為。
