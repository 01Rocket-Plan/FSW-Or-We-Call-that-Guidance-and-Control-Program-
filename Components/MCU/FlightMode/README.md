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

### 上級（US）
開關斷 → US_COAST → 1.5 s 開上級傘（定案硬體：1×SG90，依計時器）→ US_CHUTE → 著地 → US_LANDED。

## 問題表（給硬體）

| 編號 | 問題 | 軟體現況 | 硬體要做的 |
|---|---|---|---|
| P-1 | 上下級不通訊，上級分不出「墊上被碰開（假分）」和「真的分離」 | 上級看到開關斷就當分離，1.5 s 後開傘 → **墊上碰開會在墊上開上級傘** | 擇一：上級分離開關加機械保險（離軌才解除）；或上級加 IMU（UsMpu6050）讓軟體加「已離台」條件 |
| P-2 | 上級開傘計時起點 | 從「上級開關斷」起算（SSS 從下級下令起算），晚一個舵機放開的時間 | 量舵機放開到開關斷的時間；太長就調 `t_chute_us_s` |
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

### FM-18：上級沒有級間鏈路
SSS 的上級從級間鏈路收「下級已下令分離」、下令時刻、禁上級傘。repo 上下級不通訊，這三個都沒有：
- 分離證據＝上級自己的分離開關斷
- 開傘計時起點＝開關斷的那一刻（P-2）
- 禁上級傘：上級收不到下級的 SEP_FAIL／ABORT，也分不出假分（P-1）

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
| `t_chute_us_s` | **1.5** | FM-18（Issue #79；從上級看到分離開關斷開起算；原 3.2 s） |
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
| `sep_switch_open`／`contact_*` | `discreteIn` → `DiscreteSample` | 埠已接；驅動元件尚無（SIL／SSS 用模擬值） |
| `sep_ok` | — | false |
| 地面指令 | UplinkAuth（PIL） | 全 false |

## 輸出
- `modeOut[6]`：DS 部署廣播 `ds`、US 部署廣播 `us`
- `sepCmdOut`（mask 0x07，現行程式的三個軟體通道；定案硬體是 2×MG92B）＋`sepCommandedOut`（NV 閂鎖）
- `chuteCmdOut`（`stage`、`side`）＋`dsChuteCommandedOut`（下級開傘指令由 Edward 2027-01-01 定案保留，不驅動任何硬體，下級傘在分離時由脆弱繩扯出；此指令用作紀錄中的預測時間戳，供回收資料後比對實際開傘時間；`dsChuteCommandedOut` 接到 `NvFlags` 記錄）
- 舵權 `FmOutputs.authority`（SSS `_authority`）：core 已算，Controller 目前用模式自己判斷，還沒接

## 測試
`./run_host_tests.sh` → `test/FlightModeCoreTest.cpp`，27 組（SSS `test_flight_mode.py` 的 CP-* 移植＋repo 差異＋FM-20；開關、著地用模擬值），再檢查 `LogicIncomplete` 不列 FM-20：

CP-INTERLOCK、CP-HANGFIRE（計時／架回報）、CP-FINAL-COUNT（倒數最後一幀＋臍帶拔脫）、
CP-PARAM-DEFAULTS、CP-NOMINAL（ARMED → 3 s 分離 → 1.1 s 開傘 → 落地）、CP-INHIBIT-SEP、CP-BACKUP-SEP、CP-NO-EARLY-SEP、
CP-ABORT-D12、CP-ABORT-TIPOFF、CP-WATCHDOG、CP-CMD-WHITELIST、CP-PAD-ABORT、CP-ILLEGAL-TRANS、CP-CHUTE-DS、
CP-IMU-STALE、CP-PAD-SAFE、CP-SEP-FAIL、CP-FALSE-SEP、CP-ABORT-FOLLOW、CP-LAND-MAX、CP-US（逐拍檢查：t_chute_us_s 門檻前一拍不開傘、門檻當拍開傘）、
CP-RESTART-POWERON、CP-RESTART-REASONS、CP-RESTART-PRESERVE（FmState 原樣）、CP-RESTART-CENTER、CP-RESTART-NORMAL（反覆恢復後整段飛行與沒恢復逐拍一致）、CP-LOGIC-INCOMPLETE。
管線端另有 `ST-EST-FM20-FLUSH`、`ST-CTL-FM20-CENTER`、`ST-ACT-FM20-FLUSH`（各元件 README 的測試）。

## 檔案
| 檔案 | 內容 |
|---|---|
| `FlightModeCore.hpp/.cpp` | 狀態機（純 C++14） |
| `FlightMode.fpp/.hpp/.cpp` | F´ 外殼：搬輸入、送輸出、事件、NV 閂鎖、開機 FM-20 檢查（管線清空後重算）；沒有轉移判斷 |
| `test/FlightModeCoreTest.cpp` | 主機測試 |
| `run_host_tests.sh`／`run_fpp_check.sh` | 自測 |
