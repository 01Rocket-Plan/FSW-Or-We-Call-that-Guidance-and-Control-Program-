# 01RocketPlan 整車遙測／事件紀錄字典（合約 §9）

- 作者：紀錄組子Bot1
- 對照 main：`34a348e`；SdLogger FPP／實作基底：子Bot2 `7458965`（image chunk；含 #21 `3346740` Core+Sim）
- 依據：介面合約 v0.1 §9 TELEMETRY / EVENTS / LOGGING；`docs/conventions.md` §5 Base ID；main 已合併型別；Bot2 `SdLogger.fpp` 為 ID 準據
- 用途：sdLogger（子Bot2）依本表決定「記什麼」；各組仍擁有自己元件的 FPP 宣告與絕對 ID
- 規則：只有紀錄組（`0x2000–0x2FFF`）在本交付寫死具體 ID；其他組標「待該組定」或「待該組補」；**勿改** `SdLogger.fpp`（子Bot2 擁有）

## LOGGING 規則（全頻道）

| 規則 | 說明 |
|------|------|
| seq 連續 | 每個紀錄頻道／樣本序號連續；缺口發 `SeqGap(expected,got)`（0x2004）；影像 frame／chunk 缺口見 `ImageFrameGap`／`ImageChunkGap` |
| 時間戳單調 | `t_s` 只取 F´ 時間服務，不得 sleep／系統時鐘；倒退發 `TimeNonMonotonic(prev_s,now_s)`（0x2005） |
| 佇列滿 | 丟最新並發事件，**不得阻塞**呼叫端（紀錄佇列→`QueueFullDrop`；影像分塊佇列→`ImageChunkDrop`） |

---

## A. §9 TELEMETRY → 擁有元件與頻道名

| §9 項目 | 擁有元件 | 建議／既有頻道或欄位名 | 組別 Base | 具體 ID |
|---------|----------|------------------------|-----------|---------|
| flightMode | `FlightMode` | `mode`（型別 `RocketTypes.FlightModeId`，**PR #26 新數值**）／`ModePort` | MCU `0x1400` | 見 §G（tlm `0x1400`） |
| quaternion attitude | `Estimator` | 無獨立四元數遙測頻道；記 `StateOut.q_wxyz` 樣本埠（見 §G 紀錄建議） | MCU `0x1100` | 見 §G（樣本埠，非 tlm ID） |
| tilt from vertical | `Estimator` | `StateOut.tilt_rad`；遙測 `tilt_rad` | MCU `0x1100` | 見 §G（tlm `0x1102`） |
| velocity estimate | `Estimator` | `StateOut.vel_enu_mps` + `velValid`；遙測 `velU_mps` | MCU `0x1100` | 見 §G（tlm `0x1104`） |
| control-surface command angle | `Controller` → `ActuatorMgr` | `FinCmd.fin_rad[4]`（rad）；遙測 `fin1_rad`…`fin4_rad` | MCU `0x1200`／`0x1300` | 見 §G |
| control-surface command µs | `ActuatorMgr` → `ServoDriver` | `ServoCmd.pulse_us[4]`；ActuatorMgr 遙測 `pulse1_us`…`pulse4_us`（見 §G）；ServoDriver 遙測 `lastPulse0_us`…`lastPulse3_us` | MCU `0x1300`／伺服 `0x3000` | 見 §G（ActuatorMgr）；ServoDriver 待該組定（已有 tlm，opcode 待拓樸） |
| 各元件 handshake 狀態 | 各驅動 | `drvState`／`HsState`：`RocketTypes.DrvState` | 見各列 | 見下表 |
| voltage rails | `PowerMonitor` | `PowerRailTlm`（`BATT_MAIN`／`SERVO_5V`／`LOGIC_3V3`；`voltage_V`／`current_A`／`sample_age_s`） | 電源 `0x6000` | 待該組定 |
| GNSS fix | `GnssDriver` | 埠 `fixOut`→`RocketTypes.GnssFix`；tlm `FixSeq` | GNSS `0x5000` | 待該組定 |
| GNSS data age | `GnssDriver` | tlm `DataAge`（秒；欄位名無 `_s` 後綴，見 mismatch） | GNSS `0x5000` | 待該組定 |
| 每佇列／緩衝池 HWM | 見 §C | `*Hwm` | 各組 | 紀錄組已定 SdLogger（含 `ImageQueueHwm`）；其餘待該組補 |
| camera image chunk 計數／丟棄／位元組 | `SdLogger`（經 `usImageIn`／`dsImageIn`） | `ImageChunkCount`／`ImageDropCount`／`ImageBytesWritten`／`ImageFrameCount` | 紀錄 `0x2000` | **0x200D**–**0x2010**（子Bot2） |
| camera image 連續性監視 | `SdLogger` | `LastImageFrame`／`LastImageChunk` | 紀錄 `0x2000` | **0x2012**／**0x2013**（子Bot2） |

### Handshake（§9「each component's handshake status」）

| 元件 | 既有遙測名 | Base | 具體 ID |
|------|------------|------|---------|
| `ImuDriver` | `drvState` | `0x4000` | 待該組定 |
| `BaroDriver` | `HsState` | `0x4100` | 待該組定 |
| `UsMpu6050` | `drvState` | `0x4200` | 待該組定 |
| `UsDht22` | `HsState` | `0x4300` | 待該組定 |
| `GnssDriver` | `HsState` | `0x5000` | 待該組定 |
| `ServoDriver`（TAIL／GIMBAL） | `drvState` + `model`/`role`（`ServoTypes`） | `0x3000`／`0x3200` | 待該組定 |
| `SepServoDriver` | `drvState` + `model`/`role` | `0x3100` | 待該組定 |
| `SdLogger` | `HsState`（`RocketTypes.DrvState`；另有 `SdStatus`／`EnterReady`／`EnterFault`） | `0x2000` | **0x2008**（子Bot2） |
| `PowerMonitor`／`UvStateComp` | 無 `DrvState` handshake tlm | `0x6000`／`0x6200` | 待該組補（§9 要求 handshake；main 未宣告） |
| `FlightMode`／`Estimator`／`Controller`／`ActuatorMgr`／`Platform` | 應用元件，無 `DrvState`；健康看 `Estimator.aligned`、`Controller.closedLoop`、`ActuatorMgr.locked`、`Platform.overruns` | MCU 段 | 見 §G |
| `TlmSend`／`Framer`／`ComQueue`／`UplinkAuth` | 骨架 | 無線 `0x8000+` | 待該組補 |
| `DsCam`／`UsCam` | 骨架 | 相機 `0x7000+` | 待該組補 |

---

## B. §9 EVENTS → 擁有元件與事件名

| §9 項目 | 擁有元件 | 建議／既有事件名 | Base | 具體 ID |
|---------|----------|------------------|------|---------|
| every mode transition（含 trigger：sensed vs backup timer） | `FlightMode` | 已有 `ModeChanged(fromMode,toMode)`（見 §G event `0x1400`）；**尚無 `cause` 參數**（感測／備援計時須等 FlightMode 填空再加） | `0x1400` | 見 §G（缺 `cause`） |
| rate group slip | `Platform` | `LoopOverrun(dt_s)`（1 kHz 迴圈超時） | `0x1000` | 見 §G（event `0x1002`） |
| gyro saturation | `ImuDriver`／`UsMpu6050` | 既有 `GyroSaturated` | `0x4000`／`0x4200` | 待該組定 |
| control-surface limit／saturation | `ServoDriver`／`ActuatorMgr` | 伺服既有 `PulseClamped`；ActuatorMgr 有遙測 `clampCount`／`rateLimitCount`、Controller 有 `satCount`（見 §G），尚無應用層飽和事件 | `0x3000`／`0x1300`／`0x1200` | 伺服已有 clamp；應用飽和事件仍待該組補 |
| IMU fail and recovery | `ImuDriver` | 既有 `EnterFault`／`EnterReady`／`Failover` | `0x4000` | 待該組定 |
| bus error and recovery | `ImuDriver`／`UsMpu6050`／`BaroDriver`／`GnssDriver` | 既有 `BusError`／`Fault`；「recovery」多以 `EnterReady`／`StateChanged` 表達 | 環境／GNSS | 待該組定 |
| command rejected | `UplinkAuth`／`FlightMode` | 建議 `CmdRejected(cmd,reason)`（白名單／密碼錯） | `0x8300`／`0x1400` | 待該組補 |
| each SEP commanded separation | `FlightMode`／`ActuatorMgr`／`SepServoDriver` | `FlightMode.SepCommanded(mask)`、`ActuatorMgr.SepForwarded(mask)`（見 §G event `0x1401`／`0x1302`）；硬體開火既有 `SepFire(ch)` | `0x1400`／`0x1300`／`0x3100` | 見 §G；`SepFire` 待該組定 |
| parachute deploy commanded | `FlightMode` | 已有 `ChuteDsCommanded()`／`ChuteUsCommanded()`（見 §G event `0x1402`／`0x1403`）；尚無 stage／cause 參數 | `0x1400` | 見 §G |
| undervoltage load shed | `UvStateComp` | 既有 `shedL1Requested`／`shedL2Requested`／`levelChanged` | `0x6200` | 待該組定 |
| queue-full drop | 各佇列擁有者 | `SdLogger.QueueFullDrop`；`ComQueue` 等 | 見 §C／§D | SdLogger 已定；其餘待該組補 |
| channel seq discontinuity（LOGGING） | `SdLogger` | `SeqGap(expected,got)` | `0x2000` | **0x2004** |
| timestamp non-monotonic（LOGGING） | `SdLogger` | `TimeNonMonotonic(prev_s,now_s)` | `0x2000` | **0x2005** |
| image queue-full drop（LOGGING／相機分塊） | `SdLogger` | `ImageChunkDrop(dropped,queueDepth)` | `0x2000` | **0x2006** |
| image frameNumber discontinuity | `SdLogger` | `ImageFrameGap(expected,got)` | `0x2000` | **0x2007** |
| image chunkIndex discontinuity | `SdLogger` | `ImageChunkGap(frameNumber,expected,got)` | `0x2000` | **0x2008** |
| image TRUNCATED flag seen | `SdLogger` | `ImageTruncatedSeen(frameNumber,chunkIndex)` | `0x2000` | **0x2009** |

---

## C. 佇列與緩衝池 HWM（§9「every queue and buffer pool」）

| 佇列／池 | 擁有元件 | HWM 頻道名 | Base | 具體 ID |
|----------|----------|------------|------|---------|
| SdLogger 紀錄佇列 | `SdLogger` | `RecordQueueHwm` | `0x2000` | **0x2002**（local 0x02） |
| SdLogger SD 寫入緩衝池 | `SdLogger` | `SdWritePoolHwm` | `0x2000` | **0x2003**（local 0x03） |
| SdLogger 影像分塊佇列 | `SdLogger` | `ImageQueueHwm` | `0x2000` | **0x2011**（local 0x11） |
| 通訊佇列 | `ComQueue` | 待命名 | `0x8200` | 待該組補（骨架） |
| F´ `bufferManager` 等標準池 | `Platform`／F´ 標準 | 待命名 | `0x0000–0x0FFF` | 待該組補 |
| 其他組內部佇列 | 各組 | 待命名 | 各組段 | 待該組補 |

---

## D. Recorder 擁有 — SdLogger ID 表（絕對 ID = base `0x2000` + local）

### Telemetry

| Local | Absolute | Name | Type | SI／語意 |
|------:|----------|------|------|----------|
| 0x00 | **0x2000** | `WriteCount` | U32 | 成功寫入筆數 |
| 0x01 | **0x2001** | `DropCount` | U32 | 丟棄筆數 |
| 0x02 | **0x2002** | `RecordQueueHwm` | U32 | 紀錄佇列高水位（depth） |
| 0x03 | **0x2003** | `SdWritePoolHwm` | U32 | SD 寫入緩衝池高水位 |
| 0x04 | **0x2004** | `SdErrorCount` | U32 | SD／媒體錯誤累計 |
| 0x05 | **0x2005** | `SdStatus` | `SdCardStatus` | OK／INIT／BUSY／CARD_MISSING／IO_ERROR／FULL |
| 0x06 | **0x2006** | `LastSeq` | U32 | 最近接受序號 |
| 0x07 | **0x2007** | `LastT_s` | F64 | 最近接受時間戳（s） |
| 0x08 | **0x2008** | `HsState` | `RocketTypes.DrvState` | Logger handshake（子Bot2） |
| 0x09 | **0x2009** | `LoggerSeq` | U32 | 最近 logger 連續寫入序號（子Bot2） |
| 0x0A | **0x200A** | `ProducerSeq` | U32 | 最近寫入之 SampleHeader.seq（子Bot2） |
| 0x0B | **0x200B** | `CardModel` | `SdCardModel` | Micro SDHC UHS-I 16GB（子Bot2） |
| 0x0C | **0x200C** | `CardRole` | `SdCardRole` | DS_LOG / US_LOG（子Bot2） |
| 0x0D | **0x200D** | `ImageChunkCount` | U32 | 成功寫入影像分塊數（子Bot2） |
| 0x0E | **0x200E** | `ImageDropCount` | U32 | 影像佇列滿丟棄數（子Bot2） |
| 0x0F | **0x200F** | `ImageFrameCount` | U32 | 完成影像幀數（見 END）（子Bot2） |
| 0x10 | **0x2010** | `ImageBytesWritten` | U32 | 累計影像 payload bytes（子Bot2） |
| 0x11 | **0x2011** | `ImageQueueHwm` | U32 | 影像分塊佇列高水位（子Bot2） |
| 0x12 | **0x2012** | `LastImageFrame` | U32 | 最近接受 frameNumber（子Bot2） |
| 0x13 | **0x2013** | `LastImageChunk` | U32 | 最近接受 chunkIndex（子Bot2） |
| 0x14 | **0x2014** | `SdBusyCount` | U32 | flush 遇到 SD BUSY（背壓，不算錯誤）的 tick 數（相機組 Arthur；紀錄組可再改） |

### Events

| Local | Absolute | Name | Severity | 欄位 |
|------:|----------|------|----------|------|
| 0x00 | **0x2000** | `QueueFullDrop` | warning high | `dropped: U32`, `queueDepth: U32` |
| 0x01 | **0x2001** | `SdError` | warning high | `status: SdCardStatus`, `code: U8`（1 init、2 紀錄寫入、3 影像寫入、4 BUSY 連續沒進度 > 250 ms，只發一次） |
| 0x02 | **0x2002** | `EnterReady` | activity high | — |
| 0x03 | **0x2003** | `EnterFault` | warning high | `reason: U8` |
| 0x04 | **0x2004** | `SeqGap` | warning high | `expected: U32`, `got: U32`（upstream seq discontinuity） |
| 0x05 | **0x2005** | `TimeNonMonotonic` | warning high | `prev_s: F64`, `now_s: F64`（timestamp went backwards） |
| 0x06 | **0x2006** | `ImageChunkDrop` | warning high | `dropped: U32`, `queueDepth: U32`（影像佇列滿丟最新） |
| 0x07 | **0x2007** | `ImageFrameGap` | warning high | `expected: U32`, `got: U32`（frameNumber 不連續） |
| 0x08 | **0x2008** | `ImageChunkGap` | warning high | `frameNumber: U32`, `expected: U32`, `got: U32` |
| 0x09 | **0x2009** | `ImageTruncatedSeen` | warning high | `frameNumber: U32`, `chunkIndex: U32`（CamChunkFlag.TRUNCATED） |
| 0x0A | **0x200A** | `QueueDepthClamped` | warning low | `which: U8`（0＝感測、1＝影像）, `requested: U32`, `maxDepth: U32`（深度參數超過靜態上限 64／8 → 用上限） |

影像輸入：`usImageIn: CamImageOut`、`dsImageIn: CamImageOut`（相機組 `CamTypes` 定義，兩顆相機共用）（2KB 分塊；flags END=1／TRUNCATED=2）；獨立 `IMAGE_QUEUE_DEPTH`（預設 8）；頻道 `RecordChannel::IMAGE=11`。

Sim 實例：base **`0x2080`**，local 對照相同（abs = 0x2080 + local）。

FPP 硬體型號／角色：`SdCardModel.MICRO_SDHC_UHS_I_16GB`（媒體卡，Edward 定案：**Micro SDHC UHS-I 16GB**）；`SdCardRole` DS_LOG／US_LOG。讀卡模組／轉接板：**不影響軟體**（任何 SPI 或 SDMMC 介面、3.3 V 的 micro-SD 轉接板都可以），腳位進 MCU 組 ESP32 平台 PR 的全箭腳位表。SD 狀態用 `SdCardStatus`。

---

## E. §9 與 main 不一致／缺漏（不臆造）

1. **`GnssDriver` tlm `DataAge`**：語意為秒，名稱無 `_s` 後綴（慣例要求 `_s`）。字典沿用既有名，標 mismatch。
2. **Handshake**：`PowerMonitor`／`UvStateComp`／無線／相機在 main **無** `DrvState` handshake 遙測；§9 要求 each component — 標「待該組補」。MCU 應用元件見 §G。
3. **Mode transition + cause**：§G 已有 `FlightMode.ModeChanged(fromMode,toMode)`，**缺 `cause` 參數**（感測／備援計時），待 FlightMode 填空後再補。**parachute deploy**：§G 已有 `ChuteDsCommanded`／`ChuteUsCommanded`。**rate group slip**：§G 已有 `Platform.LoopOverrun(dt_s)`（event `0x1002`，嚴重度 warning low）。**command rejected**：仍待無線／FlightMode 補。
4. **ComQueue／bufferManager HWM**：元件骨架，無頻道名 — 「待該組補」。
5. **控制面角度 vs µs**：型別已拆成 `FinCmd.fin_rad` 與 `ServoCmd.pulse_us`。應用層遙測見 §G：`Controller.fin1_rad`…`fin4_rad`；`ActuatorMgr.pulse1_us`…`pulse4_us`（PR #29／#31 的 FPP 現名；曾提議改名 `finNPulse_usec` 以免 `us` 被讀成上級，但該改名尚未進入 FPP）。ServoDriver 的 `lastPulse*_us` 仍待該組定。
6. **`EnvSample.humidity_pct`／`HumTempSample`**：§9 TELEMETRY 清單未點名，但 main 註明只送 Recorder — 建議 sdLogger 仍記錄樣本埠，不另占 §9 強制 tlm ID。
7. **事件與遙測共用 local 編號空間**：F´ 實例化時 tlm／event opcode 空間分開；表中 Absolute 以「base+local」文件化，拓樸 `baseId` 指派後以 Ac 產物為準。

---

## F. 計數摘要

| 類別 | 數量 |
|------|------|
| §9 TELEMETRY 映射列（主表） | 13 |
| Handshake 列 | 12 |
| §9 EVENTS 映射列 | 17 |
| HWM 列（含占位） | 6 |
| **SdLogger 具體遙測 ID** | **21**（0x2000–0x2014；含 Bot2 0x2008–0x200C、影像 0x200D–0x2013、SdBusyCount 0x2014） |
| **SdLogger 具體事件 ID** | **11**（local 0x00–0x0A；abs 0x2000–0x200A；含影像 0x2006–0x2009、佇列上限 0x200A） |

---

## G. MCU 組（EdwardWang+Claude，2026-11-10，issue #41）

> 來源：PR #27–#31 的 `.fpp`（#31 與 #27–#30 的對應 `.fpp` 內容相同）。**絕對 ID ＝ base ＋ 宣告順序（local，從 0 起）**；遙測與事件各自一套編號空間。
> 拓樸指派 base 後以自動碼（`*ComponentAc.hpp`）為準。DsMcu／UsMcu 各自一份 ID 空間，表內數字兩邊相同。
> 二次檢查（紀錄組 Malcolm Cross，2026-11-12）：`FlightModeId` 對照已合併的 PR #26（main `20f4c16`）；其餘頻道／事件目前**只存在於未合併的 PR #27–#31**。

### `FlightModeId` 數值（對齊 PR #26）

`PAD_IDLE=0`、`ARMED=1`（這兩個不變）、`LIFTOFF=2`、`BOOST_PASSIVE=3`、`BOOST_ACTIVE=4`、`COAST=5`、`SEPARATED=6`、
`LS_DESCENT=7`、`LS_CHUTE=8`、`LS_LANDED=9`、`HANGFIRE=10`、`SEP_FAIL=11`、`ABORT=12`、`US_WAIT=13`、`US_COAST=14`、
`US_CHUTE=15`、`US_LANDED=16`、`US_CHUTE_INHIBIT=17`。舊表的 `LS_LEGS` 已移除。**解析舊紀錄檔時要用舊表。**

### Telemetry

| 元件 | Base | local → 頻道 |
|---|---|---|
| `Platform` | `0x1000` | 0 `resetReason`、1 `ticks`、2 `overruns`、3 `maxLoopDt_s` |
| `Estimator` | `0x1100` | 0 `aligned`、1 `onPad`、2 `tilt_rad`、3 `alt_m`、4 `velU_mps`、5 `accAxial_mps2`、6 `baroAge_s`、7 `gyroBiasX_rads`、8 `gyroBiasY_rads`、9 `gyroBiasZ_rads`、10 `baroRejectCount`、11 `imuStaleCount` |
| `Controller` | `0x1200` | 0 `closedLoop`、1 `holdReason`、2 `errPitch_rad`、3 `errYaw_rad`、4 `fin1_rad`、5 `fin2_rad`、6 `fin3_rad`、7 `fin4_rad`、8 `satCount` |
| `ActuatorMgr`（**只在 DsMcu**） | `0x1300` | 0 `locked`、1 `lockReason`、2 `pulse1_us`、3 `pulse2_us`、4 `pulse3_us`、5 `pulse4_us`、6 `clampCount`、7 `rateLimitCount`、8 `uvState`、9 `sepPendingMask`、10 `sepDropCount` |
| `FlightMode` | `0x1400` | 0 `mode`（`RocketTypes.FlightModeId`）、1 `role`（DS／US） |

> `ActuatorMgr` 的 `pulseN_us`＝**下級尾翼第 N 片**的 PWM 脈寬，單位**微秒（µs）**；此處 `us` 是微秒，不是上級（US）。
> 曾提議改名 `finNPulse_usec` 以免混淆，但 PR #29／#31 的 FPP 仍為 `pulse1_us`…`pulse4_us`，字典與現況對齊。上級沒有 ActuatorMgr（雲台不進控制律）。

### Events

| 元件 | Base | local → 事件（嚴重度） |
|---|---|---|
| `Platform` | `0x1000` | 0 `Boot(reason)`（activity hi）、1 `AbnormalReset(reason)`（warning hi）、2 `LoopOverrun(dt_s)`（**warning lo**） |
| `Estimator` | `0x1100` | 0 `Aligned(tilt_rad)`（activity hi）、1 `ImuStale()`（warning hi）、2 `ImuRecovered()`（activity hi）、3 `LeftPad()`（activity hi） |
| `Controller` | `0x1200` | 0 `ClosedLoopOn()`（activity hi）、1 `ClosedLoopOff(reason)`（activity hi） |
| `ActuatorMgr` | `0x1300` | 0 `Locked(reason)`（activity hi）、1 `Unlocked()`（activity hi）、2 `SepForwarded(mask)`（activity hi）、3 `SepDropped(seq)`（warning lo） |
| `FlightMode` | `0x1400` | 0 `ModeChanged(fromMode,toMode)`（activity hi；**無 cause**）、1 `SepCommanded(mask)`（activity hi）、2 `ChuteDsCommanded()`（activity hi）、3 `ChuteUsCommanded()`（activity hi）、4 `LogicIncomplete()`（warning hi；開機一次，FM 未填格填完後刪） |

### 紀錄建議（給 sdLogger）
- 1 kHz 樣本埠（`stateIn`、`finCmdIn`、`servoCmdIn`）照收；遙測頻道 1 Hz 就夠（事件在狀態改變當拍就有）。
- `FlightMode.ModeChanged` 是事後分析最重要的一條；`cause`（感測／備援計時）等 FlightMode 填空（FM-xx）時再加參數。

## H. 相機組（C1：上下級相機改 XIAO ESP32S3，2026-12-31）

- `CamModel`（`Components/Camera/CamTypes/CamTypes.fpp`，`CamStatus.model` 用）：`OV7670 = 0`、`ESP32_CAM = 1` 保留不重編；新增 `XIAO_ESP32S3 = 2`，上下級相機都用這個值。
- `CamStatus` 欄位與打包不變：`camState`、`fault`、`frameCount`、`model`、`role`。
- 新增列舉 `CamSensor`：`OV2640 = 0`、`OV3660 = 1`。只用於事件參數，不在 `CamStatus` 裡。
- 新增事件 `CamSensorDetected(sensor: CamSensor, sensorPid: U16)`（ACTIVITY_HI），`Esp32Cam`／`Esp32CamSim` 在每次 `POWER_ON` 以及 FAULT 自動重試回到 INIT 時，感測器偵測成功就發一次。偵測失敗走既有 `FaultRaised`，`CamFault::ID_MISMATCH`（沒有新增 fault 值）。事件 ID 見下表。
- 事件 `RecoverAttempt(attempt: U32, limit: U32)`（ACTIVITY_HI）自舊上級 OV7670 驅動移入 `Esp32Cam`／`Esp32CamSim`：FAULT 自動重試（K／R）每次自動重進 INIT 前發一次。預設 US_CAM 開、DS_CAM 關（參數 `FAULT_RECOVER`：0 關、1 開、其他值依角色，預設 2；`FAULT_RECOVER_K` 預設 5、`FAULT_RECOVER_R` 預設 3）。
- 相機元件 ID：DsCam `Esp32CamSim` 0x7080（真機 `Esp32Cam` 0x7000）；UsCam 改用 `Esp32CamSim` 0x7180（真機 `Esp32Cam` 0x7100）。

### H.1 相機元件的指令、事件、參數、遙測編號（C1 之後）

來源：F´ v4.4.1 產生的拓樸字典 `build-artifacts/Linux/Deployments_{DsCam,UsCam}/dict/*TopologyDictionary.json`。
「相對」＝字典裡的絕對 ID 減去元件 base id；DsCam `dsCam`（`Esp32CamSim`）base id 0x7080，UsCam `usCam`（`Esp32CamSim`）base id 0x7180。
「main」＝main `fad283e` 的同一份字典；UsCam 在 main 上是 `Ov7670DriverSim`（base id 同為 0x7180）。「—」＝main 上沒有這個項目。

**指令（相對 opcode）**

| 指令 | DsCam main | DsCam C1 | UsCam main（OV7670） | UsCam C1 |
|---|---|---|---|---|
| `POWER_ON` | 0 | 0 | 0 | 0 |
| `RESET` | 1 | 1 | 1 | 1 |
| `CAPTURE_START` | 2 | 2 | 3 | 2 |
| `CAPTURE_STOP` | 3 | 3 | 4 | 3 |
| `STOP` | — | 4 | 2 | 4 |
| `SIM_INJECT` | 4 | 5 | 5 | 5 |
| `SIM_SET_FRAME` | — | 6 | 6 | 6 |
| `FRAME_MAX_BYTES_PRM_SET`／`_SAVE` | 5／6 | 7／8 | 21／22 | 7／8 |
| `JPEG_QUALITY_PRM_SET`／`_SAVE` | 7／8 | 9／10 | — | 9／10 |
| `FAULT_RECOVER_PRM_SET`／`_SAVE` | — | 11／12 | — | 11／12 |
| `FAULT_RECOVER_K_PRM_SET`／`_SAVE` | — | 13／14 | 17／18 | 13／14 |
| `FAULT_RECOVER_R_PRM_SET`／`_SAVE` | — | 15／16 | 19／20 | 15／16 |

UsCam 在 main 上另有 `BUS_TIMEOUT_MISSES`（7／8）、`FRAME_TIMEOUT_TICKS`（9／10）、`ENTRIES_PER_TICK`（11／12）、`MODEL`（13／14）、`ROLE`（15／16）、`FRAME_PERIOD_TICKS`（23／24）的參數指令；C1 之後 UsCam 改用 `Esp32CamSim`，這些參數不存在。

**事件（相對 ID）**

| 事件 | DsCam main | DsCam C1 | UsCam main（OV7670） | UsCam C1 |
|---|---|---|---|---|
| `StateChanged` | 0 | 0 | 0 | 0 |
| `FaultRaised` | 1 | 1 | 1 | 1 |
| `FrameTruncated` | 2 | 2 | 3 | 2 |
| `RecoverAttempt` | — | 3 | 2 | 3 |
| `CamSensorDetected` | — | 4 | — | 4 |
| `PhotoEmitted` | 3 | 5 | — | 5 |

**參數（相對 ID）**

| 參數 | DsCam main | DsCam C1 | UsCam main（OV7670） | UsCam C1 |
|---|---|---|---|---|
| `FRAME_MAX_BYTES` | 0 | 0 | 7 | 0 |
| `JPEG_QUALITY` | 1 | 1 | — | 1 |
| `FAULT_RECOVER` | — | 2 | — | 2 |
| `FAULT_RECOVER_K` | — | 3 | 5 | 3 |
| `FAULT_RECOVER_R` | — | 4 | 6 | 4 |

UsCam 在 main 上另有 `BUS_TIMEOUT_MISSES` 0、`FRAME_TIMEOUT_TICKS` 1、`ENTRIES_PER_TICK` 2、`MODEL` 3、`ROLE` 4、`FRAME_PERIOD_TICKS` 8；C1 之後不存在。

**遙測**：`Status`（`CamStatus`）兩邊都是相對 0，不變。

**編號有變的項目（相對 main）**

- UsCam 指令：`STOP` 2→4、`CAPTURE_START` 3→2、`CAPTURE_STOP` 4→3；參數指令 `FRAME_MAX_BYTES_PRM_SET`／`_SAVE` 21／22→7／8、`FAULT_RECOVER_K_PRM_SET`／`_SAVE` 17／18→13／14、`FAULT_RECOVER_R_PRM_SET`／`_SAVE` 19／20→15／16。
- UsCam 事件：`RecoverAttempt` 2→3、`FrameTruncated` 3→2。
- UsCam 參數：`FRAME_MAX_BYTES` 7→0、`FAULT_RECOVER_K` 5→3、`FAULT_RECOVER_R` 6→4。
- DsCam 指令：`SIM_INJECT` 4→5；參數指令 `FRAME_MAX_BYTES_PRM_SET`／`_SAVE` 5／6→7／8、`JPEG_QUALITY_PRM_SET`／`_SAVE` 7／8→9／10。
- DsCam 事件：`PhotoEmitted` 3→5。
- DsCam 參數：沒有變。
