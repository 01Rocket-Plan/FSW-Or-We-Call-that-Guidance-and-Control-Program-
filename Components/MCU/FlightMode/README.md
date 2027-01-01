# FlightMode（飛行模式狀態機）

- 邏輯：照 SSS `sss/fsw/flight_mode.py`（2026-11-09 版）1:1 移植，**Edward 2026-11-14 授權 Claude 填**（原 CONTRIBUTING 第 7 條：Bot 不寫轉移邏輯）
- 外殼＋核心：MCU 組（EdwardWang+Claude）
- 部署：DsMcu（`role = DS`）、UsMcu（`role = US`）。**上下級沒有通訊**，各跑各的。
- Base ID：`0x1400`
- 速率：rg1kHz，排在 `estimator` 之後、`controller` 之前
- 依賴：RocketTypes、Power/NvFlags、Wireless/UmbilicalLink（`PadToRocketPort`，架 → 箭）、MCU/Platform（`ResetCause`，FM-20）

## 定案硬體
以 [docs/hardware/PINMAP.md](../../../docs/hardware/PINMAP.md) 為準。本節只更正硬體說明，FlightMode 的程式與參數沒有改。

- **飛控**：DsMcu（下級）、UsMcu（上級）都用 ESP32-S3-WROOM-1-N8R8；開發階段用 ESP32-S3-DevKitC-1-N8R8。
- **尾翼**：下級 4 片尾翼各一顆 SG90，共 4×SG90。
- **級間分離**：2×MG92B，左右各一顆（0°／180°），接 DsMcu GPIO15（左）／GPIO16（右）。分離時長臂往外轉 5～10° 釋放上級。舊的 3×MG996R 已過時。
  - FlightMode 仍送出 `sepMask=0x07`（三個軟體通道）。FlightMode 是否改成送出 0x03，**待 Edward 決定**。
  - 2×MG92B 伺服變更（S1，#95）已合併。目前 `ActuatorMgr` 與 `SepServoDriver` 都會遮掉 bit2，只保留 0x03（左 bit0 = GPIO15、右 bit1 = GPIO16），左右兩顆同時動作。錯開邏輯與參數 `sepStagger_s` 已移除。
- **下級降落傘（DsMcu）沒有作動器**：傘塞在傘艙，由一條可斷的脆弱繩連接上級；級間分離時，脆弱繩把下級傘扯出，同時斷開。
  - FlightMode 仍會照原本的計時發出下級開傘指令（`chuteCmdOut`）並記錄 `ChuteDsCommanded`。**Edward 2027-01-01 定案保留這個指令**。此指令不驅動任何硬體，下級傘是在級間分離時由脆弱繩扯出。此指令用作紀錄中的預測時間戳；回收資料後，用來比對事件發生時間與實際開傘時間大約相差多少。
- **上級降落傘**：1×SG90，轉 90°，由 UsMcu 依計時器驅動（GPIO4）。舵機轉開上蓋後，彈簧頂出上級的上半部並拉出上級傘。目前的上級開傘驅動為 `ChuteServoDriver`（#99）；UsMcu SIL 拓樸已接到 `chuteServoDriverSim`。
- **上級雲台已取消**，UsMcu 沒有雲台 PWM。程式裡留下的雲台相關事件名稱（`DROP_GIMBAL_DS`、`GIMBAL_US`）只是既有軟體內容，不代表定案硬體有雲台。
- **相機**：上下級都用 XIAO ESP32S3。DsCam 在下級尾端外掛相機盒；UsCam 在上級底部相機盒，鏡頭朝下。兩台都用 I2C 與各自的飛控連線。舊的 OV7670（上級）與 ESP32-CAM／OV2640（下級）已過時，相機部署待相機組改。
- **分離偵測**：不新增分離偵測開關，兩級都不分配分離偵測 GPIO。沿用現有分離偵測邏輯與先前算好的參數。下文的「分離開關斷」沿用軟體輸入與流程的原有稱呼。

## 填空狀態

| 編號 | 內容 | SSS 對應 | 狀態 |
|---|---|---|---|
| FM-P | 門檻參數（`FmParams`，數字見下表） | `FlightParams` L103–138 | ✅ |
| FM-01 | 每拍清脈衝 | `tick` L192–194 | ✅ |
| FM-02 | IMU 過期累計 | `tick` L199–202 | ✅ |
| FM-03 | 解保險互鎖 | `tick` L204 | ✅ **repo 差異**：看發射架安檢結論（見下） |
| FM-04 | 地面指令過濾、LEGAL 表 | `tick` L207–223 | ✅ 邏輯；**中止來源 PIL 接**（UplinkAuth） |
| FM-05 | 假分禁傘 | `tick` L225–227 | ✅ |
| FM-06 | D12 自動中止（傾角、角速度、看門狗） | `tick` L229–252 | ✅ |
| FM-07 | PAD_IDLE → ARMED | `tick` L255–259 | ✅ 架進 ARMED／COUNTDOWN |
| FM-08 | ARMED：FIRE、離台、HANGFIRE | `tick` L260–281 | ✅ **repo 差異**：FIRE＝架點火證據（見下） |
| FM-08b | HANGFIRE | `tick` L282–285 | ✅ |
| FM-09 | LIFTOFF → BOOST_PASSIVE | `tick` L286–288 | ✅ |
| FM-10 | BOOST_PASSIVE → BOOST_ACTIVE | `tick` L289–293 | ✅ |
| FM-11 | 燃盡 → COAST | `_maybe_coast` L374–391 | ✅ |
| FM-12 | 分離 | `_maybe_sep` L393–410 | ✅ **進 COAST 後 3 s 分離**（Edward 授權，Issue #73；原 4 s；0.8 s 抑制窗保留；`sep_ok` 恆 false） |
| FM-13 | SEPARATED → LS_DESCENT／SEP_FAIL | `tick` L298–307 | ✅ |
| FM-14 | 下級開傘（分離後 1.1 s，accel_high 抑制） | `_maybe_chute_ds` L412–427 | ✅（Edward 授權，Issue #73；原 3.1 s） |
| FM-15 | LS_CHUTE → LS_LANDED | `tick` L310–315 | ✅ |
| FM-16 | SEP_FAIL 側傘 | `tick` L316–317 | ✅ |
| FM-17 | ABORT 後續 | `tick` L318–326 | ✅ |
| FM-18 | 上級（US 部署） | `_tick_us` L478–518 | ✅ **repo 差異**：沒有級間鏈路（見下；問題表 P-1） |
| FM-19 | 組輸出 | `tick` L331–350 | ✅ `sepMask=0x07`（現行程式仍送三個軟體通道；定案硬體是 2×MG92B，見「定案硬體」）；SEP_FAIL 時 `ChuteCmd.side=true` |
| FM-20 | 重啟恢復 | SSS 沒有 | ✅ **Edward 2026-12-04 定規則並授權（Issue #81）**：舵機回中 → 清過期佇列 → 積分歸零 → 用新值重算（管線清空後重算，**不重設飛行狀態**；見下）；NvFlags phase 這次不寫 |

分離開關、著地接觸在軟體裡只是輸入（`DiscreteSample`）。SIL／SSS 用模擬值餵；定案硬體不新增分離偵測開關，沿用現有邏輯與先前算好的參數
（見上面「定案硬體」）。驅動元件還沒有，所以 F´ 部署裡這兩個輸入目前恆 false。

開機會發一次 `LogicIncomplete` 警告（只剩中止指令來源 PIL 接；FM-20 已填）。PIL 接好後刪掉事件。

### FM-20：重啟恢復（Edward 2026-12-04 授權，Issue #81）
規則：「繼舵機回中後，清空佇列與所有排程把飽和的積分削掉，然後重新開始」。
**語意（Edward 同日更正）**：「全拆重來」只是**把壞掉的佇列清空，再輸入新鮮的數值重算一次**，是資料／控制**管線**的清空後重算，
**不是重設飛行狀態、不是把火箭解體**。第一個新樣本會瞬間跳值（預期、可接受）；陀螺中位數視窗重新暖機（前 4 筆直通），不會誤刪新值。

- **誰觸發**：拓樸設定階段 `flightMode.setResetCause(platform.resetCause())`；FlightMode 開機第一拍、`tick` 之前跑一次。
  只有異常重開（`isAbnormalReset`：WATCHDOG／BROWNOUT／PANIC，跟 Platform `AbnormalReset` 同一條）才走；正常 `POWER_ON`（以及 SOFTWARE、UNKNOWN）什麼都不做。
  另有可呼叫入口 `FlightMode::recover(cause)`（不看重開原因；給 SSS「MCU 當機／醒來」之後用；要在 rg1kHz 鏈同一執行緒呼叫）。
- **四步（順序固定，`FlightModeCore::restartRecovery()`＋拓樸綁的 `IRecoveryHooks`）**：
  1. 舵機回中：Controller 丟掉過期 StateOut、下一拍鎖中位一次；ActuatorMgr 丟掉過期舵機命令與速率限制狀態（四路 → 中位）；FlightMode 恢復那一拍舵權固定 CENTER
  2. 清掉過期佇列：Estimator 的陀螺中位數視窗（Issue #71）、最新 IMU／氣壓樣本；Controller 的過期 StateOut
  3. 積分類累計歸零：Estimator 墊上對準累加（只在還沒對準時有意義）。Controller 是純 PD、沒有積分；FlightMode 沒有積分
  4. 用新鮮值繼續算（Estimator 的下一個新樣本當第一筆）
- **刻意保留（不是佇列，是飛行狀態）**：
  - FlightMode：模式、離台／COAST／分離／點火計時、FIRE 閂、待送分離／開傘脈衝、已下令／中止／禁傘記憶（`FmState` 一個欄位都不動）；不丟地面指令（可能是 ABORT）
  - ActuatorMgr 分離路：待送分離遮罩、SepCmd 序號；NvFlags 閂鎖與已釋放遮罩
  - Estimator：姿態、垂直 KF（高度／速度）、水平速度積分、陀螺零偏、氣壓基準；Controller：發射參考與目前模式
- **給地面站**（既有事件機制，沒有新遙測）：看門狗／例外 → `RestartRecovery(reason)`「MCU 斷訊，正在重啟」；
  欠壓 → `RestartCheckPower(reason)`「請檢查接線或電力系統」。Platform 另外照舊發 `Boot`／`AbnormalReset`。
- **真的重開機（RAM 清空）**：FlightMode 照目前行為從初始模式起跑（DS `PAD_IDLE`、US `US_WAIT`），這次沒有加任何處理；管線端本來就是空的，清空等於沒事做。
- NvFlags 不讀不寫；`phase` 這次不寫（Edward：先不做）。
- SIL 的 `LinuxPlatformHal` 固定 `POWER_ON` → SIL 不會自動走恢復；ESP32 HAL 接上後才會有真的重開原因。

### 一次飛行的流程（DS）
1. 架 ARMED → 箭 ARMED；架點火（或倒數剩 ≤ 0.15 s）→ 閂 FIRE
2. 加速度 > 5 m/s² 持續 20 ms → LIFTOFF → 下一拍 BOOST_PASSIVE → BOOST_ACTIVE
3. 燃盡（< −5 m/s² 持續 20 ms）→ COAST
4. **COAST + 3 s → 下令分離（定案硬體：2×MG92B）→ SEPARATED**；分離時，脆弱繩把下級傘扯出並斷開
5. 分離開關斷 → LS_DESCENT；**5 s 內沒斷 → SEP_FAIL**（開側傘、禁上級傘）
6. 分離下令 + 1.1 s → 軟體發出下級開傘指令 → LS_CHUTE（Edward 2027-01-01 定案保留此指令；此指令不驅動任何硬體，下級傘在分離時由脆弱繩扯出，此指令用作紀錄中的預測時間戳）
7. 著地接觸，或離台 50 s → LS_LANDED

D12 或已驗證中止 → ABORT：立刻分離＋開傘各一次；之後開關斷 → LS_DESCENT，5 s 沒斷 → SEP_FAIL。

### 上級（US）：斷線偵測＋時間分門＋MPU6050 確認（FM-18b，Edward 2026-12-31 授權）

硬體介面：上下級之間拉兩條細導線，分離時一起扯斷：
1. **訊號線**：`UsMcu GPIO21 ↔ DsMcu GPIO21`（兩端皆為**開汲極** `GPIO_MODE_INPUT_OUTPUT_OD`，關閉內部上下拉，**禁止推挽互打**；各掛一顆外部 **10 kΩ 上拉電阻到各自 3.3 V**）。
2. **共地線**：`UsMcu GND ↔ DsMcu GND`。

這條單線同時承載兩件事：（1）**架上上級 GO／NO-GO 點火互鎖**（US → DS）；（2）**飛行中上級分離斷線偵測**（DS 拉低當參考地，分離扯斷後 US 讀到外部上拉 HIGH）。由 `Mcu.BreakwireDriver`（UsMcu，Base ID `0x1480`，讀 FPP 參數 `usBreakwireGpio=21`）與 `Mcu.DsBreakwireDriver`（DsMcu，Base ID `0x1480`，讀 FPP 參數 `dsBreakwireGpio=21`）實作，核心邏輯在 `BreakwireInterlockCore`（純 C++ 主機可測）。不新增遙測頻道；`FlightModeCore` 狀態機與三段時間邏輯一行未動。

#### 單線開汲極點火互鎖與交接協議（`BreakwireInterlockCore`，1 kHz／1 拍＝1 ms）

```
階段      │ Phase 1（發射台上：US GO）  │ Phase 1（US NO-GO／US 斷電）│ 交接（DS 離台）       │ Phase 2（飛行 → 分離）
──────────┼─────────────────────────────┼─────────────────────────────┼───────────────────────┼──────────────────────────────
US 腳位   │ 50 ms 釋放 / 50 ms 拉低     │ 停止方波並持續釋放          │ 釋放期讀 LOW 滿 20 ms │ 永久釋放（純輸入讀斷線）
DS 腳位   │ 每 50 ms 在線路 HIGH 時     │ 同樣持續發 5 ms 在線脈衝    │ 進 LIFTOFF → 停止脈衝 │ 持續拉低（忽略上級狀態）
          │ 拉低 5 ms（在線脈衝）       │                             │ 並改為持續拉低        │
導線電位  │ ‾‾┐ ┌‾‾‾‾‾‾┐   ┌‾‾‾‾‾‾      │ ‾‾‾‾‾┐   ┌‾‾‾‾‾┐   ┌‾‾‾‾‾     │ ‾┐                    │                     ┌────────
（線與）  │   └─┘      └───┘   └───     │      └───┘     └───┘     └──  │  └────────────────    │ ────────────────────┘（扯斷）
          │   ↑DS 5 ms 脈衝（在 US 釋放半週期內）                                              │
DS 結論   │ 排除自己脈衝後，連續 2 個   │ 逾 300 ms 無有效半週期      │ 閂鎖 Phase 2          │ 忽略（不再發 NO-GO）
          │ 有效半週期 → GO             │ → NO-GO                     │                       │
US 送 FM  │ 300 ms 內收到 DS 脈衝       │ 同左（US 釋放時看得到脈衝） │ 閂鎖 Phase 2（連著）  │ LOW=false；扯斷 HIGH=true
          │ → sepSwitchOpen=false       │                             │                       │ （20 ms 去彈跳）
```

- **Phase 1（發射台上）**：
  - **US 端心跳**：GO 時輸出 10 Hz 開汲極方波（`halfPeriodMs = 50 ms` 釋放／50 ms 拉低；開機起手先釋放 50 ms）。收到 `flightMode.usNoGoOut(true)` 時立刻停止方波並持續釋放。
  - **DS 端在線脈衝（DS → US）**：架上（`PAD_IDLE`／`ARMED`／`HANGFIRE`）DS 每 `dsPulsePeriodMs = 50 ms` 在線路為 HIGH 時（US 的釋放半週期，或 US NO-GO／停擺而持續釋放時）開汲極拉低 `dsPulseWidthMs = 5 ms`；若到期時線路為 LOW（US 正在拉低）就等線路回到 HIGH 再發。開機後線路第一次為 HIGH 就發第一個脈衝。**DS 不論 US 是否 GO 都持續發脈衝**，離台進入 Phase 2 後停止脈衝。
  - **DS 端心跳判斷**：量測相鄰電位翻轉間隔，寬度落在 `[minHalfPeriodMs, maxHalfPeriodMs] = [30, 75] ms` 才算有效半週期。**DS 量測時排除自己的脈衝**：自己脈衝期間與釋放後 `releaseBlankMs = 2 ms` 內，沿用脈衝前的電位，所以自己的 5 ms 脈衝不會被當成邊緣。開機預設 **fail-safe NO-GO**，連續 `confirmHalfPeriods = 2` 個有效半週期轉 GO（事件 `UsInterlockGo`）；逾 `hbTimeoutMs = 300 ms` 未見有效半週期——**US 斷電**、**US 自檢 NO-GO**、**US 當機卡低或卡高**、**架上斷線**或**對地短路**——一律 NO-GO（事件 `UsInterlockNoGo`「未收到上級狀態，禁止發射」），經 `dsBreakwire.usGoOut → umbilicalLink.usGoIn` 撤掉臍帶 `RocketStatus.ready`，PadMcu 拒絕 ARM 或中止倒數（PadMcu 程式零修改）。
  - **US 端判斷下級是否在線**：US 只在自己釋放期間觀察線路。釋放期間 LOW 連續 `usPulseMinMs～usPulseMaxMs = 2～12 ms` 後回到 HIGH → 收到一個 DS 在線脈衝（連著）。1 ms 的 LOW 抖動不算。連續 `usPulseLossMs = 300 ms` 沒收到 DS 脈衝 → 判定斷開，**回報 `sepSwitchOpen=true`**，交給 `FlightMode` 既有 20 ms 去彈跳與退回做法（未閂鎖離台，或開機起從未見過連著即 `us_bw_broken_at_boot`）。開機後 300 ms 內收到 DS 脈衝 → 連著；開機起 300 ms 都沒收到 → 斷開。判定斷開時發 `UsDsLinkLost`，之後又收到脈衝時發 `UsDsLinkSeen`。
  - **參數依據**：
    - `dsPulsePeriodMs = 50 ms`：等於 US 半週期，US 每個 50 ms 釋放半週期內約有一次脈衝機會；即使某次脈衝剛好落在 US 拉低半週期而被延後，兩次可見脈衝的間隔仍遠小於 300 ms。
    - `dsPulseWidthMs = 5 ms`：足以被 1 ms 取樣看到（至少 4～5 拍），又遠小於交接確認 20 ms。
    - `usPulseMinMs = 2 ms`：大於 1 ms 單拍抖動；`usPulseMaxMs = 12 ms`：5 ms 脈衝加上取樣與時脈誤差仍在範圍內，且比 20 ms 交接少 8 ms。
    - `usPulseLossMs = 300 ms`：＝6 個脈衝週期，與 DS 心跳逾時 `hbTimeoutMs = 300 ms` 相同；加上 20 ms 去彈跳與 1.5 s 讀秒，分離後上級重開機約 1.8 s 內開傘。
  - **脈衝與交接的區分**：DS 脈衝最長被認定到 12 ms；DS 離台後持續拉低，US 要連續讀到 LOW 滿 `handoffConfirmMs = 20 ms` 才交接。兩者之間有 8 ms 餘裕；13～19 ms 的 LOW 既不算脈衝也不交接。
- **Phase 2（交接與分離偵測）**：
  - **交接依據**：DS 僅在收到自身 `FlightMode` 進入離台後飛行態（`LIFTOFF` 及之後飛行模式，不含 `PAD_IDLE`／`ARMED`／`HANGFIRE`）時閂鎖 Phase 2，發 `DsBreakwireHoldLow` 並**持續開汲極拉低 GPIO21**，從此忽略上級狀態與斷線。
  - **US 採樣時機與交接**：US 在釋放期間每 1 ms 採樣一次；連續讀到 LOW 滿 `handoffConfirmMs = 20 ms` 即單向閂鎖 Phase 2（發 `UsHandoffLatched`），永久釋放輸出並改為純輸入：`LOW → sepSwitchOpen=false`（連著）、`HIGH → sepSwitchOpen=true`（分離扯斷），送入 `FlightMode` 既有 20 ms 去彈跳與三段時間／退回邏輯。最壞相角下（DS 離台瞬間 US 剛開始 50 ms 拉低半週期），交接延遲約 70 ms，遠小於 `T_lock = 1200 ms`。DS 在 Phase 1 的 5 ms 脈衝不會觸發交接。
- **電氣設計（ESP32-S3-WROOM-1-N8R8，3.3 V 邏輯）**：
  - 兩端均採開汲極 `GPIO_MODE_INPUT_OUTPUT_OD`、關閉內部上下拉；開機先寫輸出位準 1（釋放）再設方向，避免上電瞬間誤拉低。
  - 外部上拉：US 端 10 kΩ 接 US 3.3 V、DS 端 10 kΩ 接 DS 3.3 V。兩級連接時等效並聯上拉 `R_eff = 10 kΩ ∥ 10 kΩ = 5 kΩ`；分離扯斷後各端保有獨立 10 kΩ 上拉，US 立即上拉至 3.3 V（HIGH）。
  - 邏輯電位（ESP32-S3 規格）：`V_OH ≈ 3.3 V`、`V_OL ≈ 0 V`、`V_IH = 0.75 × 3.3 V = 2.475 V`、`V_IL = 0.25 × 3.3 V = 0.825 V`。
  - 最壞灌電流（任一端拉低）：連接時 `I_sink = 3.3 V / 5 kΩ = 0.66 mA`；分離後 `I_sink = 3.3 V / 10 kΩ = 0.33 mA`（遠低於 ESP32-S3 GPIO 灌電流上限 28 mA）。
  - RC 上升時間：假設導線雜散電容 100 pF，連接時 `τ = 5 kΩ × 100 pF = 0.0005 ms`、分離後 `0.001 ms`，遠小於 1 ms 拍距、2 ms 遮蔽窗與 5 ms 脈衝寬度。
  - 單側斷電行為：若 US 斷電（3.3 V＝0 V），其 GPIO21 內部 ESD 鉗位二極體可能透過 DS 10 kΩ 上拉將線鉗在約 0.3～0.7 V（`I ≤ 0.30 mA`，在安全範圍內）；無論線路卡低或卡高，DS 都看不到方波 → 必轉 NO-GO。若 DS 斷電而 US 有電，DS 無法對 PadMcu 報 `ready`，同樣無法點火；但 US 收不到 DS 脈衝，300 ms 後會判定斷開並走退回做法開傘（見下方上電順序）。
- **上電順序（發射前檢查必做）：「先開下級電源，再開上級」**。若 US 開機時 DS 尚未上電或未開始發脈衝，US 在 300 ms 後判定斷開，未閂鎖離台的退回做法會在去彈跳 20 ms＋`t_chute_us_s` 1.5 s 後**在架上開傘**。
  - DS 比 US 晚開機、但在 US 開機後 300 ms 內開始發脈衝：US 在 300 ms 前收到脈衝 → 連著，不開傘（主機測試：DS 晚 200 ms）。
  - DS 晚於 US 開機後 300 ms 才上電：US 已判定斷開，退回做法開始讀秒；即使 DS 之後上電、US 又收到脈衝，已開始的讀秒也不會取消（主機測試：DS 晚 1000 ms → 開傘）。
- **飛行中重開機與剩餘風險**：
  - **US 在分離前重開機**：DS 已持續拉低，US 開機起手是釋放態，連續讀到 LOW **第 20 拍**直接進入 Phase 2（連著），全程不拉低；分離扯斷後走退回做法（20 ms 去彈跳＋1.5 s）開傘。
  - **US 在分離後重開機**：導線已斷，US 收不到 DS 脈衝也看不到 DS 拉低，開機起 300 ms 後回報斷開，走退回做法開傘（主機測試 CP-BI-13）。
  - **架上 US 重開機、DS 正常**：US 在 300 ms 內收到 DS 脈衝 → 連著，不開傘（主機測試 CP-BI-14）。
  - **架上斷線被扯斷**：DS 失去心跳 → NO-GO 擋發射；US 300 ms 收不到脈衝 → 回報斷開，退回做法會在架上開傘（與原本退回做法「發射台誤扯可能開傘」一致）。
  - **DS 飛行中異常重開（已處理）**：FM-20 不恢復飛行態，重開後的 DS 會回到 Phase 1 發 5 ms 脈衝，已在 Phase 2 的 US 會把脈衝之間的 HIGH 視為斷線而提早開傘。處理方式：DS 觀察到自身 FlightMode 進入飛行態（離台）時，`dsBreakwire` 經專用埠 `dsBreakwire.dsLiftoffLatchedSetOut → nvFlags.dsLiftoffLatchedSet` 把 NvFlags 的專用布林欄位 `dsLiftoffLatched` 設為 true；開機經 `dsBreakwire.dsLiftoffLatchedGetOut → nvFlags.dsLiftoffLatchedGet` 讀取。`dsLiftoffLatched` 存在 NvFlags 紀錄的閂鎖位元組（索引 [6]）的 bit2，舊紀錄此位元為 0，預設 false。NvFlags 的 `phase` 欄位與其語意完全不動（Issue #81，Edward 延後使用）。開機時拓樸在 `nvFlags.configure()` 之後呼叫 `dsBreakwire.configureBoot(platform.resetCause())`：
    - 重開原因是異常（`isAbnormalReset()`：WATCHDOG／BROWNOUT／PANIC）且讀到離台標記 → 直接進 Phase 2 持續拉低、不發脈衝，並發 `DsBreakwireResumeHoldLow` 事件（主機測試 CP-BI-19：US 維持連著、不開傘）。
    - 異常重開但沒有離台標記（架上）→ 維持 Phase 1，開機預設 NO-GO，不會自行進 HOLD_LOW 讓 GO 成立（主機測試 CP-BI-20）。
    - **清除規則**：重開原因不是異常（POWER_ON／SOFTWARE／UNKNOWN）時，若 `dsLiftoffLatched` 為 true 就把它清為 false，並維持 Phase 1（主機測試 CP-BI-21）。也就是整機斷電再上電、或軟體重開會清除；異常重開不清除。沒有另外的架上清除指令。
    - **限制（照實註明）**：DS 在飛行中**完全掉電**後再上電是 POWER_ON，會清除標記並回到 Phase 1，這時 US 仍可能看到斷線；掉電期間 DS 本來就放開線路，這段無法靠標記補救。標記寫入失敗時下一拍重試並發 `DsLiftoffFlagWriteFail`；若在寫入成功前就重開，標記不存在，會回到 Phase 1。
    - **後端限制**：NvFlags 的 ESP32 NVS 後端尚未實測（見 `Components/Power/NvFlags/README.md`）。目前 DsMcu 實際使用的是 `RamNvStore`（RAM 儲存），SIL／主機測試亦同，程序結束就消失，所以 SIL 無法跨重開保留標記；主機測試以同一個 RAM 儲存重新建立 NvFlagsCore 模擬保留。實機要等 NVS 後端接上並實測後，這個恢復才會跨重開生效。
- **生效條件（點火聯鎖尚未生效）**：本 PR 只完成兩端驅動、協議核心與 `UmbilicalLinkCore` 的 ready 門檻。**在 `UmbilicalLink` 的 F´ 外殼放進 DsMcu 拓樸，而且 `dsBreakwire.usGoOut → umbilicalLink.usGoIn` 接上之前，上級 NO-GO 不會撤掉 `RocketStatus.ready`，點火聯鎖不生效**；這段接線由無線組（Viktor）負責。`UmbilicalLink` 外殼已放入 DsMcu 拓樸，但這條線尚未接上，`dsBreakwire.usGoOut` 目前仍沒有接收端。
- **`UmbilicalLinkCore` 修改內容（無線組檔案，最小修改）**：`UmbilicalLink.fpp` 新增輸入埠 `usGoIn: RocketTypes.UsInterlockPort` 與參數 `usGoMaxAge_s`（預設 0.5 s）；`UmbilicalLinkCore` 新增 `setUsInterlockGo(go, now_s)` 與三個成員（`m_usGo`、`m_usGoAt_s`、`m_haveUsGo`）；`computeReady()` 在原本的 BIT 檢查之後、模式檢查之前加上上級互鎖門檻。原本的 BIT、模式判斷與送幀邏輯不變。新增參數 `requireUsInterlock`（預設 `false`）：`false` 且從未呼叫 `setUsInterlockGo()` → 沿用原本的 ready 判斷，不套互鎖門檻；一旦呼叫過 `setUsInterlockGo()` → 檢查 `usGo` 與 `usGoMaxAge_s`；`requireUsInterlock = true` 時，從未收到結論就視為 NO-GO（fail-safe）。**外殼接上 `usGoIn` 時應把 `requireUsInterlock` 設為 `true`**，否則外殼漏送結論時不會擋住發射。
- **Base ID**：`0x1480` 在 UsMcu 由 `usBreakwire`（`Mcu.BreakwireDriver`）使用，在 DsMcu 由 `dsBreakwire`（`Mcu.DsBreakwireDriver`）使用。F´ 的 Base ID 是每個部署各自一份，兩個部署不會衝突。
- **合併依賴警告（環境感測組 `UsMpu6050`）**：`UsMpu6050` 目前在靜置時只要連續 `stuckN`（預設 50 筆）讀值相同就會進 `FAULT_STUCK` 停送樣本，進而觸發 `UsMpuNoGo`。**點火聯鎖生效後，`UsMpuNoGo` 會真的撤掉 `RocketStatus.ready` 擋住每一次發射**，因此實箭發射前**必須等環境感測組（Farhad）修好 `UsMpu6050` 靜置 `FAULT_STUCK` 誤判**。

上級沒有臍帶與級間鏈路，離台時刻（`t_liftoff_s`）由 `usMpu6050.mpuOut[1] -> flightMode.mpuIn` 確認：當 MPU6050 三軸加速度合量淨加速度 `|a| - 9.80665 > a_liftoff_mps2`（5.0 m/s²）連續滿 `n_accel_s`（20 ms／20 拍）時閂鎖離台時刻（沿用既有離台門檻，下級離架觸發邏輯完全不動）。

斷線軟體去彈跳：`sepSwitchOpen` 須連續 HIGH 滿 `t_us_bw_debounce_s`（**20 ms／20 拍**）才算有效斷開；任何短於 20 ms 的震動瞬斷／抖動都會歸零重算、不誤判。

#### 退回做法（Edward 授權：寧可早開，不能不開）
三段時間與 `T_Lock2` 都必須先閂鎖到離台（`t_liftoff_s ≥ 0`）才會起算。若遇到以下情況，上級永遠無法閂鎖離台，原本會導致傘打不開：
- MPU6050 在發射台上就故障或沒資料；
- `UsMpu6050` 因靜置誤觸發 `FAULT_STUCK` 停送樣本且不會恢復；
- 上級在飛行中重開機（RAM 清空、`t_liftoff_s` 回到 `-1`，滑行段加速度近 0 不會重新閂鎖）。

因此規定：**只要尚未閂鎖離台（`t_liftoff_s < 0`），或開機時斷線已經是斷的（從開機起未見過連著即完成去彈跳）**，一律退回舊做法：斷線去彈跳完成後**直接進 `US_COAST` 開始 `t_chute_us_s`（1.5 s）開傘讀秒**。`us_bw_broken_at_boot` 一旦設為 true 就不會清除（直到重開機）。
- **取捨（照實註明）**：在發射台上尚未離台時，如果不小心把斷線扯斷超過 20 ms，退回做法會啟動 1.5 s 讀秒並開傘（19 ms 以內的短暫抖動仍會被去彈跳濾掉）。這是為了讓飛行中 MPU 失效或重開機時，偵測到去彈跳後的斷線仍能開傘而接受的取捨；若未閂鎖離台且斷線一直讀到連著，上級的開傘邏輯不會開傘；發射台上 MPU 故障由自檢＋單線開汲極點火聯鎖擋下（撤掉臍帶 `RocketStatus.ready`；DsMcu 已有 `UmbilicalLink` 外殼，但須待 `dsBreakwire.usGoOut → umbilicalLink.usGoIn` 接上才生效），滑行段重開機則是已知剩餘風險（見下方「未閂鎖離台且斷線一直連著」）。

#### 時間軸（已閂鎖離台且開機時斷線連著；全由 `t_liftoff_s` 起算，`T_lock < T_Lock1 < T_Lock2`）

| 時間區間 | 條件 | 動作 |
|---|---|---|
| **未閂鎖離台／開機時斷線已斷** | 去彈跳後斷線斷開 | **退回舊做法**：直接進 `US_COAST`，開始 `t_chute_us_s`（1.5 s）開傘讀秒（含發射台誤扯） |
| **0 ～ `T_lock`**（< 1.20 s／1200 ms） | 斷線斷開 | 當下不採信（不進讀秒、不標可疑）；**Abort 例外**（離台後收到已驗證 Abort 立即進 `US_CHUTE_INHIBIT`） |
| **`T_lock` ～ `T_Lock1`**（1.20 s ～ 3.40 s） | 去彈跳後斷線 **且** MPU6050 在斷線前後 **±Δt（±150 ms）** 內測得**有限**加速度尖峰 `|a| ≥ 15.0 m/s²`（排除 `NaN`／`Inf`） | 進 `US_COAST`，開始 `t_chute_us_s`（1.5 s）開傘讀秒 |
| **`T_lock` ～ `T_Lock1`**（1.20 s ～ 3.40 s） | 只有斷線、MPU6050 未在 ±150 ms 內確認（含 `NaN`／`Inf`） | 標為可疑（`us_sep_suspect`，發事件 `UsSepSuspect`），維持 `US_WAIT`、暫不讀秒 |
| **≥ `T_Lock1`**（≥ 3.40 s／3400 ms） | **電位判斷**：只要去彈跳後斷線是斷的（包含 `T_lock` 前就斷且一路斷著者，以及先前標為可疑且仍斷開者） | 進 `US_COAST`，開始 `t_chute_us_s`（1.5 s）開傘讀秒，不再等 MPU6050 |
| **≥ `T_Lock2`**（≥ 12.5 s／12500 ms，`T_us_backup`） | 不論斷線與 MPU6050 讀值（除非已 Abort 禁傘或已開傘） | **立刻開傘**（進 `US_CHUTE`，發 `UsBackupChuteCommanded` 與 `ChuteUsCommanded`） |

- **Abort 與 `T_Lock2` 的現行行為（待 Edward 確認）**：目前離台後收到已驗證 Abort 會設 `us_chute_inhibit=true` 並進入 `US_CHUTE_INHIBIT`，**連 `T_Lock2` 也不會開傘**。此項正在等 Edward 確認最終語意，確認前先維持現行寫法。

開傘後（`US_CHUTE`）著地接觸或離台滿 `t_land_max_s`（50 s）→ `US_LANDED`。

#### 上級分離參數推算依據（全部來自 repo 既有參數）
- **`t_us_sep_lock_s`（`T_lock`）＝ 1.20 s（1200 ms）**：`t_burnout_min_s (0.40 s) + t_sep_inhibit_s (0.80 s) = 1.20 s`。依下級 FM-11／FM-12 規則，離台後 0.40 s 前不得判燃盡、進 COAST 後 0.80 s 內禁止分離，因此 1.20 s 前不可能有正常分離，且嚴格早於預定分離時間（≥ 3.40 s）。
- **`t_us_sep_lock1_s`（`T_Lock1`）＝ 3.40 s（3400 ms）**：`t_burnout_min_s (0.40 s) + t_sep_backup_s (3.00 s) = 3.40 s`。此為預定分離的最早可能時刻；進入此區間後若 MPU6050 失效，單憑斷線即可啟動 1.5 s 開傘讀秒。
- **`t_us_backup_s`（`T_Lock2`／`T_us_backup`）＝ 12.5 s（12500 ms）**：`t_burnout_max_s (8.0 s) + t_sep_backup_s (3.0 s) + t_chute_us_s (1.5 s) = 12.5 s`。即使在最長燃盡窗（8.0 s）下，正常分離加上 1.5 s 開傘讀秒也在 12.5 s 完成，不會搶在正常流程前誤觸。`T_Lock2` 只在已閂鎖離台後才會作用；已閂鎖離台後，若未 Abort 禁傘且尚未開傘，即使斷線壞、MPU 壞或兩者皆壞，時間到仍會備援開傘（未閂鎖離台時 `T_Lock2` 不會開傘；發射台上 MPU 故障由自檢拒絕點火，前提是本分支的點火聯鎖已生效（`UmbilicalLink` 外殼放進 DsMcu 拓樸且 `dsBreakwire.usGoOut → umbilicalLink.usGoIn` 已接上），滑行段重開機加上斷線一直讀到連著仍是已知剩餘風險，見下方「未閂鎖離台且斷線一直連著」）。注意：`t_sep_backup_s`（3.0 s）是下級下令分離的計時器，維持原狀不拿來當上級備援。
- **`a_us_sep_spike_mps2` ＝ 15.0 m/s²**：MPU6050 採感測器原生三軸合量 `|accel_sensor_mps2|`（不受板子擺向影響）。滑行段阻力合量遠低於 1 g（9.81 m/s²），15.0 m/s²（約 1.53 g）可明確區分彈簧分離脈衝與滑行雜訊，且遠低於 MPU6050 飽和門檻（156 m/s²）。
- **`t_us_sep_window_s`（±Δt）＝ 0.150 s（150 ms／150 拍）**：`UsMpu6050` 跑 `rg100Hz`（10 ms 一筆）、斷線去彈跳 20 ms，±150 ms 涵蓋前後約 15 筆取樣，足以吸收彈簧推開與斷線拉斷之間的機械時差，又遠小於開傘讀秒（1500 ms）。
- **`t_us_bw_debounce_s` ＝ 0.020 s（20 ms／20 拍）**：與既有 `n_accel_s`（20 ms）、`n_burnout_s`（20 ms）一致，濾除震動瞬斷。

#### 失效保底行為
- **斷線壞（永遠沒斷，已閂鎖離台）**：過 `T_Lock2`（12.5 s）立刻備援開傘。
- **MPU6050 離台後失效（無尖峰／FAULT 停送）**：斷線在 `T_Lock1` 後（含 `T_lock` 前就斷且一路斷著者，或先前標可疑至 `T_Lock1` 仍斷開者）啟動 1.5 s 讀秒開傘；若連斷線也沒斷，由 `T_Lock2` 開傘。
- **兩者都壞（離台後）**：由 `T_Lock2`（12.5 s）立刻備援開傘。
- **MPU6050 在發射台上就壞／`FAULT_STUCK` 誤殺／飛行中重開機**：未閂鎖離台（或開機時斷線已斷）時走**退回做法**——斷線去彈跳後直接進 `t_chute_us_s`（1.5 s）開傘讀秒。本分支已透過 GPIO21↔GPIO21 單線開汲極互鎖把發射台上的 NO-GO 送到 DsMcu，由 `UmbilicalLinkCore::computeReady()` 撤掉 `RocketStatus.ready` 使 PadMcu 拒絕點火（`UmbilicalLink` F´ 外殼待無線組 #37-3 接上後即全鏈打通）。
- **未閂鎖離台且斷線一直連著（雙重故障，Edward 決定）**：若始終未閂鎖離台，**而且**斷線一直讀到連著，上級的開傘邏輯會一直停在 `US_WAIT`，傘不會開；`T_Lock2` 和退回做法在這種情況下都不會開傘。本次不改分離或開傘邏輯，依原因分兩種情況說明：
  - **MPU6050 在發射台上故障或 `FAULT_STUCK`**：由發射台上自檢（FM-18c）送出 NO-GO（`UsMpuNoGo`），拒絕點火來擋下。本 PR 已實作點火聯鎖：上級 `UsMpuNoGo` 時停止 GPIO21 心跳方波，DsMcu 逾 300 ms 判定 NO-GO 並透過 `UmbilicalLinkCore::setUsInterlockGo(false)` 撤掉臍帶 `RocketStatus.ready`，PadMcu 拒絕點火（依賴 Farhad 修正 `UsMpu6050` 靜置 `FAULT_STUCK` 誤判，且實機上需無線組補齊 `UmbilicalLink` F´ 外殼 #37-3）。
  - **已知剩餘風險（滑行段重開機＋斷線故障）**：上級在滑行段重開機、沒有重新閂鎖離台，**而且**斷線一直讀到連著，這種雙重故障仍是已知剩餘風險：上級會一直停在 `US_WAIT`，傘不會開。發射台上自檢在離台後已停止；點火聯鎖 PR 合併後也無法處理這種飛行中的情況。

### 發射台上自檢（FM-18c，Edward 2026-12-31 決定）

目的：在**尚未離台**時，上級自己檢查 MPU6050 健康度，有問題就發 F´ 事件通知地面站並停止 GPIO21 心跳方波，由 DsMcu 經 `UmbilicalLinkCore` 撤掉臍帶 `RocketStatus.ready` 擋住 PadMcu 點火（架上斷線本身亦會使 DsMcu 失去心跳而擋住點火）。若真在 MPU 異常狀態下發射且未閂鎖離台，上節的退回做法只有在斷線去彈跳後為斷開時才會開始開傘讀秒；若斷線一直讀到連著，傘不會開（見上方「未閂鎖離台且斷線一直連著」）。時間規則（`T_lock`／`T_Lock1`／`T_Lock2`）不變，不加燃盡判斷。

| 檢查項目 | 不健康的條件 | 連續滿 | NO-GO 事件（warning high） | 恢復條件 | 恢復事件 |
|---|---|---|---|---|---|
| MPU6050 | 沒收到樣本、樣本過期或無效（外殼：超過 50 ms 沒有新的有效樣本就標無效）、合量非有限（NaN／Inf）、或靜置不合理：`\| \|a\| − 9.80665 \| > a_us_mpu_pad_tol_mps2` | `t_us_mpu_pad_fault_s`＝1.00 s（1000 ms／1000 拍） | `UsMpuNoGo`：「上級 MPU 異常，禁止發射」 | NO-GO 後健康連續滿 `t_us_mpu_pad_recover_s`＝1.00 s | `UsMpuGo`：「上級 MPU 恢復正常，解除禁止發射」 |
| 斷線（GPIO21） | 去彈跳後為斷開（HIGH）；去彈跳同 `t_us_bw_debounce_s`＝20 ms，短於 20 ms 的抖動不算斷開 | `t_us_bw_pad_fault_s`＝1.00 s（1000 ms／1000 拍），從去彈跳成立那一拍起算 | `UsBreakwireNoGo`：「上級斷線未接好，禁止發射」 | NO-GO 後去彈跳後為連著（LOW）連續滿 `t_us_bw_pad_recover_s`＝1.00 s | `UsBreakwireGo`：「上級斷線恢復接好，解除禁止發射」 |

- 兩個檢查各自計數：連續不健康中途出現一拍健康就重新計數；恢復中途出現一拍不健康也重新計數。事件只在狀態改變時各發一次。
- 合併結果：`FmOutputs.usLaunchNoGo = usMpuNoGo ∨ usBreakwireNoGo`（core 輸出；沒有新增遙測頻道）。
- 離台後：兩項檢查停止，旗標凍結在離台前的值，**不參與任何飛行判斷**。NO-GO 不會改變離台後的分離、開傘或備援行為（主機測試逐拍比對）。
- 發射台上斷線去彈跳後斷開除發 NO-GO 通知（持續滿 1.00 s）外，也會觸發上節的**未離台退回做法**（去彈跳後 1.5 s 開傘）；19 ms 以內抖動不觸發開傘也不發 NO-GO。
- 非有限值（NaN／Inf）不算離台證據：上級離台閂鎖多一個「合量必須是有限值」的條件，避免 Inf 被當成推力而閂鎖離台、凍結自檢。其他離台條件不變；下級離架觸發不動。
- 參數依據：
  - `a_us_mpu_pad_tol_mps2`＝5.0 m/s²：沿用既有 `a_liftoff_mps2`（5.0）。靜置時偏離 1 g 不到離台門檻的都算合理；靜置讀到 0 或接近 0 會被判不合理。
  - 四個時間窗都是 1.00 s（1000 ms）：大於 `UsMpu6050` 開機自測所需時間（`selftestSamples` 預設 10 筆，100 Hz），也大於外殼 50 ms 的過期判定與 20 ms 去彈跳，避免開機或瞬間擾動誤報。
- **已知限制（UsMpu6050 既有行為）**：`UsMpu6050` 在讀值連續 `stuckN`（預設 50）筆完全相同時會進 `FAULT_STUCK`，之後不再送有效樣本。SIL 預設的靜置讀值完全不變，所以約 0.5 s 後會 FAULT、樣本停送，再過 50 ms 外殼標為過期，持續滿 1.00 s 後會報 MPU NO-GO。實機靜置時若讀值也完全不變，同樣會發生。本次沒有改 `UsMpu6050`，需要環境感測組確認靜置 stuck 判定是否適用。
- **發射許可在哪裡**：實際的發射互鎖在發射架控制器（PadMcu，無線組）。發射架看的是下級 DsMcu 經臍帶送的 `RocketStatus.ready`；UsMcu 沒有臍帶。本分支讓上級 NO-GO 時停止 GPIO21 心跳方波，DsMcu 逾 300 ms 判定 NO-GO 後撤掉臍帶 `RocketStatus.ready`，PadMcu 就不點火；**`UmbilicalLink` F´ 外殼已放進 DsMcu 拓樸，但要等 `dsBreakwire.usGoOut → umbilicalLink.usGoIn` 接上（無線組 Viktor）之後才生效**。在那之前，NO-GO 只透過上述 F´ 事件送到地面站，要禁止發射需要地面站或發射架配合。PadMcu 程式沒有修改；無線組 `UmbilicalLink` 只加了 `usGoIn` 埠、`usGoMaxAge_s` 參數與 `computeReady()` 的 fail-safe 門檻。

## 問題表（給硬體）

| 編號 | 問題 | 軟體現況 | 硬體要做的 |
|---|---|---|---|
| P-1 | 上下級不通訊，上級分不出「墊上被碰開（假分）」和「真的分離」 | **採退回做法取捨（Edward 授權）**：為避免 MPU 架上故障／`FAULT_STUCK`／飛行中重開機導致傘打不開，未閂鎖離台時斷線去彈跳（20 ms）後直接進 1.5 s 讀秒開傘（發射台誤扯可能開傘）；已閂鎖離台後才啟用 `T_lock`／`T_Lock1`／`T_Lock2` | UsMcu GPIO21 斷線環路（外部 10 kΩ 上拉到 3.3 V、接 GND）；`BreakwireDriver`（`0x1480`）已接至 `flightMode.discreteIn` |
| P-2 | 上級開傘計時起點 | 從上級確認分離的時刻起算（斷線去彈跳並符合時間規則；退回做法為去彈跳完成時）（SSS 從下級下令起算），晚一個舵機放開的時間 | 量舵機放開到開關斷的時間；太長就調 `t_chute_us_s` |
| P-3 | 分離開關、著地接觸的電氣定義 | 輸入是 `DiscreteSample.sepSwitchOpen`／`groundContact`（true＝斷開／著地） | 驅動要照這個定義輸出；`hdr.valid=false` 時軟體保留上一筆 |

> 定案硬體不新增分離偵測開關，上表 P-1～P-3 保留為既有問題與軟體輸入定義的紀錄；其中加裝分離相關機構的建議不是現行硬體方案。分離偵測邏輯與先前算好的參數都不變。

## repo 差異（和 SSS 不一樣的地方）

### FM-03／07：解保險＝看發射架的安檢結論
SSS 的四條件（seated、點火迴路、READY、地面鏈路）在 repo 由**發射架即時安檢**：PadController 的 `kPadPermitMask`
（箭到位、點火迴路、實體鑰匙、架傾角、導軌、架電、地面鏈路、臍帶鏈路、箭 READY）全綠才會進 ARMED，任一紅燈退回 SAFE。
箭經臍帶 UART（`UmbilicalLink.padStatusOut`）只看架的結論：

| 箭這邊 | 條件 |
|---|---|
| `interlock` | 架狀態夠新（`linkOk`）∧ 架有收到箭（`ROCKET_LINK_OK`）∧ 架在 ARMED／COUNTDOWN／IGNITION／RELEASED／LIFTED_OFF |
| `arm`（SSS ARM 指令） | 同上，且架在 ARMED／COUNTDOWN（架已收到簽名過的 ARM） |

### FM-08：FIRE＝架點火證據（衝突 C-1，gate C15：點火只在架）
箭不在點火迴路裡。ARMED 時看到下列任一就閂 FIRE：
1. 架旗標 `IGNITER_ON`，或架已在 IGNITION／RELEASED／LIFTED_OFF；
2. **架在 COUNTDOWN 且剩 ≤ `t_fire_lead_s`（0.15 s）**——臍帶 10 Hz 一幀，點火那幀可能還沒到臍帶就被拔掉；
   沒有這條，箭會永遠看不到點火、起飛偵測不會開，然後臍帶逾時把箭退回 PAD_IDLE（飛行中！）。`t_fire` 用倒數推回 T=0。

閂了以後（點火後臍帶本來就會拔脫）：
- 架狀態變舊 **不**回 PAD_IDLE（SSS 會；repo 不行）
- 架狀態還新且架回 SAFE（最後一幀後倒數被中止）→ PAD_IDLE、解閂
- 架狀態還新且架回報 HANG_FIRE／HOLD_ABORT／NO_LIFTOFF → HANGFIRE
- 其餘照 SSS：加速度 > 5 m/s² 持續 20 ms → LIFTOFF；`t_fire` 後 1 s 沒離台 → HANGFIRE

### FM-04：中止
SSS 用密碼；repo 用「通過 UplinkAuth（HMAC＋白名單）的 ABORT」＝`FmGroundCmd.abortValid`。外殼目前沒有來源（白名單也還沒有 ABORT opcode），**PIL 時接**。
墊上（離台前）的中止走發射架，不走這裡（SSS 同：只在飛行中受理）。

### FM-18／FM-18b：上級沒有級間鏈路（改用斷線＋時間分門＋MPU6050 確認）
SSS 的上級從級間鏈路收「下級已下令分離」、下令時刻、禁上級傘。repo 上下級不通訊，改由上級自決：
- 分離證據＝UsMcu GPIO21 斷線（去彈跳 20 ms）搭配 `T_lock`／`T_Lock1`／`T_Lock2` 與 MPU6050（`mpuIn`）±150 ms 尖峰確認
- 開傘計時起點＝確認分離的那一刻（`T_lock`～`T_Lock1` 雙重確認，或 `T_Lock1` 後單獨斷線），或退回做法下斷線去彈跳完成的那一刻；已閂鎖離台且達 `T_Lock2`（12.5 s）則直接開傘（已 Abort 禁傘除外）
- 發射台上誤扯斷線**不一定**被忽略，**P-1 尚未完全解決**：
  - 在發射台上一律忽略的只有短暫斷開：HIGH 未滿 `t_us_bw_debounce_s`（20 ms／20 拍）就恢復連著。
  - 尚未閂鎖離台（`t_liftoff_s < 0`），或開機時斷線已斷（`us_bw_broken_at_boot`）：斷線連續 HIGH 滿 20 ms／20 拍，即走退回做法，直接進 `US_COAST` 開始 `t_chute_us_s`（1.5 s）讀秒；之後即使重新接回也不會取消讀秒，讀秒結束且條件允許時會開傘。因此發射台上誤扯可能開傘。
  - 斷線完成去彈跳時已閂鎖離台（含同一拍閂鎖），且開機時斷線連著：離台後未滿 `T_lock` 時，當時斷開不採信（不進讀秒、不標可疑）。若在 `T_Lock1` 前恢復連著且之後沒有再次形成有效斷開，不會因這次斷開開始讀秒（`T_Lock2` 備援仍有效）；若到 `T_Lock1` 仍是斷的，就在 `T_Lock1` 開始 `t_chute_us_s` 讀秒。
  - 已閂鎖離台後若收到本級已驗證 Abort（不受 `T_lock` 限制）仍進 `US_CHUTE_INHIBIT`

## FM-P 參數（`FlightModeCore.hpp` `FmParams`）

| 名稱 | 值 | 用在 |
|---|---:|---|
| `a_liftoff_mps2` | 5.0 | FM-08 |
| `n_accel_s` | 0.020 | FM-08 |
| `t_hang_s` | 1.0 | FM-08 |
| `t_fire_lead_s` | 0.15 | FM-08（repo 加的） |
| `v_active_mps` | 8.0 | FM-10 |
| `t_passive_min_s`／`t_passive_max_s` | 0.10／0.50 | FM-10 |
| `a_burnout_mps2` | −5.0 | FM-11 |
| `n_burnout_s` | 0.020 | FM-11 |
| `t_burnout_min_s`／`t_burnout_max_s` | 0.40／8.0 | FM-11 |
| `t_sep_inhibit_s` | 0.80 | FM-12 |
| `t_sep_backup_s` | **3.0** | FM-12（Issue #73） |
| `t_sep_fail_s` | 5.0 | FM-13、17 |
| `t_chute_ds_s` | 1.1 | FM-14（Issue #73） |
| `t_chute_us_s` | **1.5** | FM-18（Issue #79；上級確認分離後讀秒；原 3.2 s） |
| `t_us_sep_lock_s` | **1.20** | FM-18b `T_lock`（`t_burnout_min_s + t_sep_inhibit_s`，1200 ms） |
| `t_us_sep_lock1_s` | **3.40** | FM-18b `T_Lock1`（`t_burnout_min_s + t_sep_backup_s`，3400 ms） |
| `t_us_backup_s` | **12.5** | FM-18b `T_Lock2`／`T_us_backup`（`t_burnout_max_s + t_sep_backup_s + t_chute_us_s`，12500 ms） |
| `a_us_sep_spike_mps2` | **15.0** | FM-18b MPU6050 分離加速度尖峰門檻（三軸合量） |
| `t_us_sep_window_s` | **0.150** | FM-18b MPU6050 ±Δt 比對窗（150 ms／150 拍） |
| `t_us_bw_debounce_s` | **0.020** | FM-18b 斷線軟體去彈跳窗（20 ms／20 拍） |
| `a_us_mpu_pad_tol_mps2` | **5.0** | FM-18c 發射台 MPU 靜置合理範圍（沿用 `a_liftoff_mps2`） |
| `t_us_mpu_pad_fault_s` | **1.00** | FM-18c MPU 不健康連續滿 → NO-GO（1000 ms） |
| `t_us_mpu_pad_recover_s` | **1.00** | FM-18c MPU NO-GO 後健康連續滿 → 解除（1000 ms） |
| `t_us_bw_pad_fault_s` | **1.00** | FM-18c 發射台斷線斷開連續滿 → NO-GO（1000 ms） |
| `t_us_bw_pad_recover_s` | **1.00** | FM-18c 斷線 NO-GO 後連著連續滿 → 解除（1000 ms） |
| `t_land_max_s` | 50.0 | FM-15 |
| `tilt_abort_rad` | 30° | FM-06 |
| `rate_abort_rads` | 100°/s | FM-06 |
| `t_abort_hold_s` | 1.0 | FM-06 |
| `t_abort_min_s` | 0.20 | FM-06 |
| `t_watchdog_s` | 20.0 | FM-06 |
| `t_imu_stale_s` | 0.020 | FM-02 |
| `a_high_mps2` | 5.0 | FM-14 `accel_high`（SSS 夾具定義） |
| `sep_ok` 門檻 | 未定（gates D14） | FM-12（輸入恆 false） |

門檻是 C++ 預設值；要 HIL 現場改再開成 F´ param。SSS 的 `abort_password` **不入庫**。

## 輸入對照

| SSS `Meas` | repo 來源 | 外殼 |
|---|---|---|
| `accel_u_mps2` | `StateOut.accAxial_mps2` | ✅ |
| `v_est_mps` | `|StateOut.vel_enu_mps|` | ✅ |
| `tilt_rad` | `StateOut.tilt_rad` | ✅ |
| `rate_rads` | `hypot(rate_body_rads[1], [2])`（俯仰＋偏航） | ✅ |
| `imu_fresh` | `StateOut.imuValid` | ✅ |
| `accel_high` | `accel_u_mps2 > a_high_mps2`，core 裡算 | ✅ |
| `seated`／`loop_ok`／`ready`／`ground_link` | 架安檢 `padStatusIn`（`padState`、`flags`、`countdown_s`、`linkOk`） | ✅ 埠已加；拓樸待 UmbilicalLink 外殼 |
| `sep_switch_open`／`contact_*` | `discreteIn` → `DiscreteSample` | US 斷線已接 `Mcu.BreakwireDriver`（`0x1480`，GPIO21 開汲極互鎖）；DS 端對應為 `Mcu.DsBreakwireDriver`（`0x1480`，`dsBreakwireGpio=21`）；DS 分離開關與著地接觸驅動尚無 |
| `mpu_valid`／`mpu_accel_mag_mps2` | `mpuIn` ← `usMpu6050.mpuOut[1]`（`Mpu6050Sample`） | ✅ 已接 UsMcu 拓樸（超過 50 ms 無新樣本標無效） |
| `sep_ok` | — | false |
| 地面指令 | UplinkAuth（PIL） | 全 false |

## 輸出
- `modeOut[6]`：DS 部署廣播 `ds`、US 部署廣播 `us`
- `sepCmdOut`（mask 0x07，現行程式的三個軟體通道；定案硬體是 2×MG92B）＋`sepCommandedOut`（NV 閂鎖）
- `chuteCmdOut`（`stage`、`side`）＋`dsChuteCommandedOut`（下級開傘指令由 Edward 2027-01-01 定案保留，不驅動任何硬體，下級傘在分離時由脆弱繩扯出；此指令用作紀錄中的預測時間戳，供回收資料後比對實際開傘時間；`dsChuteCommandedOut` 接到 `NvFlags` 記錄）
- 舵權 `FmOutputs.authority`（SSS `_authority`）：core 已算，Controller 目前用模式自己判斷，還沒接

## 測試
`./run_host_tests.sh` → `test/FlightModeCoreTest.cpp`，44 組（SSS `test_flight_mode.py` 的 CP-* 移植＋repo 差異＋FM-18b 上級斷線逐拍驗證＋FM-18c 發射台自檢＋FM-20；開關、著地用模擬值），再檢查 `LogicIncomplete` 不列 FM-20：

CP-INTERLOCK、CP-HANGFIRE（計時／架回報）、CP-FINAL-COUNT（倒數最後一幀＋臍帶拔脫）、
CP-PARAM-DEFAULTS、CP-NOMINAL（ARMED → 3 s 分離 → 1.1 s 開傘 → 落地）、CP-INHIBIT-SEP、CP-BACKUP-SEP、CP-NO-EARLY-SEP、
CP-ABORT-D12、CP-ABORT-TIPOFF、CP-WATCHDOG、CP-CMD-WHITELIST、CP-PAD-ABORT、CP-ILLEGAL-TRANS、CP-CHUTE-DS、
CP-IMU-STALE、CP-PAD-SAFE、CP-SEP-FAIL、CP-FALSE-SEP、CP-ABORT-FOLLOW、CP-LAND-MAX、CP-US（逐拍檢查：t_chute_us_s 門檻前一拍不開傘、門檻當拍開傘）、
CP-US-PAD-PULL-FALLBACK、CP-US-BEFORE-LOCK、CP-US-ABORT-LOCK、CP-US-DUAL-CONFIRM、CP-US-SUSPECT-LOCK1、CP-US-AFTER-LOCK1、CP-US-DEBOUNCE、CP-US-FAILSAFE、
CP-US-PAD-MPU（發射台 MPU 自檢）、CP-US-PAD-BW（發射台斷線自檢）、CP-US-PAD-NOGO-FLIGHT（NO-GO 不改離台後邏輯）、
CP-US-FALLBACK-MPU-DEAD、CP-US-FALLBACK-MPU-STUCK、CP-US-FALLBACK-REBOOT-BROKEN、CP-US-FALLBACK-REBOOT-INTACT、CP-US-SPIKE-NONFINITE、CP-US-BW-HAL、
CP-RESTART-POWERON、CP-RESTART-REASONS、CP-RESTART-PRESERVE（FmState 原樣）、CP-RESTART-CENTER、CP-RESTART-NORMAL（反覆恢復後整段飛行與沒恢復逐拍一致）、CP-LOGIC-INCOMPLETE。
管線端另有 `ST-EST-FM20-FLUSH`、`ST-CTL-FM20-CENTER`、`ST-ACT-FM20-FLUSH`（各元件 README 的測試）。

## 檔案
| 檔案 | 內容 |
|---|---|
| `FlightModeCore.hpp/.cpp` | 狀態機（純 C++14） |
| `FlightMode.fpp/.hpp/.cpp` | F´ 外殼：搬輸入、送輸出、事件、NV 閂鎖、開機 FM-20 檢查（管線清空後重算）；沒有轉移判斷 |
| `test/FlightModeCoreTest.cpp` | 主機測試 |
| `run_host_tests.sh`／`run_fpp_check.sh` | 自測 |
