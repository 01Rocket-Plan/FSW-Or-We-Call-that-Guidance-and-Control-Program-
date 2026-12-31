# ChuteServoDriverSim（上級開傘 SG90，Sim）

- Owner: servo group (Evgeny)，S2
- 硬體：**上級降落傘 1×SG90**，UsMcu **GPIO4，LEDC ch 0，timer 0，50 Hz**（`docs/hardware/PINMAP.md` §1、§4；腳位在 `Components/Servo/Pwm/ServoPwmPins.hpp` 的 `CHUTE_*`）
- 機構（PINMAP §1.1）：舵機轉開後，上蓋由右下往左上翻，連帶把左邊的舌片扯掉；彈簧把上級的上半部頂出去，同時拉出上級傘。PINMAP §1：舵機**轉 90°**
- 這是 Sim 版，沒有硬體 I/O；行為和 `ChuteServoDriver` 相同（共用 `ChuteCore`）。Base ID 0x3280。UsMcu SIL 拓樸已接：`flightMode.chuteCmdOut → chuteServoDriverSim.cmdIn`，rg1kHz member 1
- Formal identity：`model=SG90`、`role=CHUTE`（ServoTypes）；不符 → SELFTEST 進 FAULT + `ModelRoleMismatch` + `EnterFault(reason=3)`。允許組合 `(SG90, CHUTE)`
- 真驅動和 Sim 共用 `Components/Servo/ChuteCore`；Sim 另外把命令脈寬送進 `Sg90SimDevice` 模擬軸角

## 觸發：計時器在 FlightMode

PINMAP 說上級傘「依計時器」執行。這個計時器在 **FlightMode**（FM-18）：上級在 `US_WAIT` 看到自己的分離開關斷開後進入 `US_COAST`，經過 `t_chute_us_s`（預設 1.5 s）、加速度不高、沒有被禁上級傘時，FlightMode 從 `chuteCmdOut` 送出一筆 `ChuteCmd(stage=US, valid=true)`。

本驅動**不自己計時**，也不改 FlightMode。它只收 `cmdIn`（`RocketTypes.ChuteCmdPort`）。

## 行為

- 握手 OFF→INIT→SELFTEST→READY／FAULT，和其它伺服驅動相同。READY 後輸出 `closed_us`。
- 只有在 READY 時才接受命令。丟棄條件與原因碼：未 READY（1）、seq 沒有比上一筆新（2）、`valid=false`（3）、`stage` 不是 US（4）、已在 FAULT（5）。同一原因連續丟棄只記第一筆 `CmdDropped`。
- 接受後**開傘一次**：輸出 `open_us`，記 `ChuteDeployed`，之後一直保持 `open_us`。
- 已開傘後再收到命令：舵機不動，只記第一筆 `ChuteAlreadyDeployed`。
- 欠壓不擋開傘（傘通道永不卸載）；`UvSeen` 只在 UvState 改變時記。
- FAULT 時保持關閉位置，不開傘。
- SELFTEST 也會檢查參數：`closed_us`、`open_us` 必須在 `pulse_min_us`～`pulse_max_us` 內，而且兩者不能相同，否則 FAULT（reason 1）。

## 參數

| 參數 | 預設 | 說明 |
|---|---|---|
| `model` | `SG90` | |
| `role` | `CHUTE` | |
| `closed_us` | 1500 | 關閉位置，預設中位。**開／關角度與方向 TBD**（PINMAP §8 第 5 項） |
| `open_us` | 2000 | 開啟位置 = 中位 +90°（SG90 1000–2000 µs ↔ −90°…+90°）。方向相反時設 1000。**TODO verify on bench** |
| `pulse_min_us`／`pulse_max_us` | 1000／2000 | SG90 常數 |
| `selftest_deadline_s` | 1.0 | |

## 限制

- **只開一次只在這次開機內有效。** NvFlags 沒有上級傘的閂鎖（只有 `sepReleased` 和 `dsChuteCommanded`），所以重開機後驅動回到關閉位置，也不記得已經開過。FlightMode 的 `chute_us_fired` 同樣只在 RAM。要跨重開機只開一次，需要電源組在 NvFlags 加上級傘閂鎖，再開埠給本驅動。
- 遙測：`drvState`、`lastSeq`、`deployed`、`pulse_us`、`uvState`、`model`、`role`、`dropCount`（1 Hz；開傘當下立刻寫 `deployed`／`pulse_us`）。

## 自測

```
CXX="python3 -m ziglang c++" bash Components/Servo/run_sim_host_tests.sh
```
`ChuteCore` 測試涵蓋：握手與 READY 前不開（arming）、計時命令開傘並保持、只開一次、丟棄條件、型號／角色不符與自測失敗、反向參數、欠壓不擋。
