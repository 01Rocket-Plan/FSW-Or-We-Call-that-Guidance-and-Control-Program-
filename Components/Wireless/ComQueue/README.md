# ComQueue

- 負責：無線組（子Bot1）
- Base ID：`0x8200`
- 範圍：P0..P4 下行優先佇列；`buffOut → framer`；`comStatusIn ← linkDriver`（與載體無關，WiFi／LoRa／BLE 通用）
- **passive**＋**guarded** `comIn[5]`（多 rate group 入列，元件 mutex）；`run`＝sync，僅 Core 0 rg100Hz
- 每 `run` 最多 `maxPktsPerRun`（預設 4，≥1）幀；不一次排空
- Viktor：若 rg 預算爆掉再改 active

## 行為摘要
- 同層 FIFO；跨層 P0→P4 嚴格優先
- 全層滿丟最新（拒收並計數）；P0 放關鍵事件，先發生的不能被後來的擠掉
- 只留最新（`setLatestOnly(層, apid)`）：該 apid 在該層最多排一幀，新幀原位覆蓋未送出的舊幀，計入 `coalesceCount`、不算丟包。P0 的 GNSS fix 用這個：送出去的一定是最新座標，也不會塞滿 P0 擠掉事件；P0 已被事件塞滿且沒有排隊中的 fix 時，新 fix 照常被拒（事件優先）
- `EVT_QUEUE_FULL_DROP` ≤1 次／100 tick，附累計數
- `comStatusIn` 忙碌時不推進
- Core 無 sleep／無鎖；執行緒安全靠 F´ guarded mutex（host 測試用 `std::mutex` 模擬）

## 分層表（誰進哪一層）

Edward 2026-11-08 定案、2026-11-09 改 GNSS fix 進 P0（PR #17 審查）。頻寬飽和時 GPS 與關鍵事件最先送，其次 P1 導航，再來健康／診斷。
入列端（TlmSend、各事件來源）在拓樸接線時照此表接到 `comIn[層號]`；頻道名見
`Components/Recorder/TELEMETRY_EVENT_DICTIONARY.md`。

| 層 | 內容 | 來源元件 |
|---|---|---|
| P0 | 關鍵事件：模式轉移、指令被拒（CmdRejected）、ABORT 回覆、SEP 分離、開傘指令、IMU 失效、低壓卸載；**GNSS fix（位置），只留最新** | FlightMode、UplinkAuth、SepServoDriver、ImuDriver、UvStateComp、GnssDriver |
| P1 | 導航：Estimator 姿態四元數／傾角／速度、IMU | Estimator、ImuDriver |
| P2 | 健康：flightMode 週期回報、電源三軌電壓、舵面指令角 | FlightMode、PowerMonitor、ActuatorMgr |
| P3 | 診斷：各元件 handshake、佇列 HWM／丟包數、GNSS data age | 各驅動、各佇列擁有者、GnssDriver |
| P4 | 可犧牲：相機縮圖／分塊（若下傳）、除錯文字事件 | DsCam／UsCam、各元件 |

GNSS fix 的 apid 尚未定義；拓樸整合時定好後，在 F´ 殼初始化呼叫 `setLatestOnly(P0, <GNSS fix apid>)`。

嚴格優先代表 P0／P1 持續滿載時 P3／P4 會餓死，這是預期行為；`QueueHwmP*`、`DropCountTotal` 可在地面看出哪層在丟。

## 分層排程（Issue #64）

嚴格優先的副作用是 P3／P4 在 P0～P2 有東西時永遠餓死，連 P3 的佇列統計都送不出去；同層多來源也會互相壟斷。Issue #64 加入兩個隔離層（tier）與層內規則，由參數啟用，預設關閉以維持既有行為。

### 啟用與時槽
- `configureTiers(tier1Slots, tier2Slots)`；F´ 殼在 `loadParams()` 以參數 `tier1Slots`（預設 4）／`tier2Slots`（預設 1）呼叫。
- 兩者皆 0 → 關閉分層，回到舊行為（嚴格優先＋登記制只留最新）。只有一邊是 0 會被拒絕（回 false、不改設定），否則另一層拿不到保留時槽。被拒絕時 F´ 殼發事件 `TierConfigRejected(tier1Slots, tier2Slots)`（warning low；同一組值只發一次），保留原設定。
- tier1 ＝ P0～P2（GPS、舵機動作、事件、姿態）；tier2 ＝ P3～P4（診斷、相機等）。
- 每個週期有 `tier1Slots + tier2Slots` 個「發送機會」（一次 dequeue 成功＝一個機會）；前 `tier1Slots` 個給 tier1、後 `tier2Slots` 個給 tier2。
- 工作守恆：時槽擁有層是空的就借給另一層（`tierEmptySlotLent` 計數）。**tier1 的時槽被借走時時槽位置不前進**（tier1 資料稀疏時不會被相機燒光時槽）；tier1 服務一幀、tier2 擁有或被借出的時槽才前進；兩層都空時不前進。
- 單位是「幀」不是「空中時間」；相機幀較大時佔的空中時間比例會比幀數比例高。相機分塊酬載上限由相機組定（待辦）。

### 層內規則（分層啟用時）
- 事件（`type == 0x02`）與其他非狀態、非檔案的 type（例如 CMD 0x04、ACK 0x05）：**保證送達**。FIFO、不合併、不覆蓋；層內先於狀態資料送出；環滿才拒收新幀，且一定計數。
- 狀態資料（`type == 0x01`）：**只留最新**，以 (層, apid) 自動判定，同一 (層, apid) 最多排一幀，新幀原位覆蓋（`coalesceCount` 累計）。不再依賴 `setLatestOnly` 登記表。
- 檔案（`type == 0x03`，相機分塊等）：FIFO、滿了丟最新；排在同層狀態資料之後，所以相機分塊不會擠掉佇列統計幀。
- 狀態資料之間：**依 apid 輪流**（每個 tier 一個「上次送到哪個 apid」游標，從游標之後找下一個有排隊的 apid），同層任何一個 apid 都不會被另一個壟斷。

### tier1 內份額（Issue #64 後續 F-4）

tier1 內原本「事件類跨 P0～P2 全部先送」，P0 一旦被事件灌滿，tier1 每個時槽都送事件，P1／P2 的狀態資料（姿態、健康）餓死（審查項 F-4）。份額把 tier1 內再按優先層保留發送機會。

- `configureTierShares(p0Share, p1Share, p2Share)`；F´ 殼在 `loadParams()` 以參數 `tier1ShareP0`（預設 1）／`tier1ShareP1`（預設 3）／`tier1ShareP2`（預設 1）呼叫。
- `(0,0,0)` → 關閉份額，行為與舊版完全一致（跨優先層事件先送）。Core 建構後預設關閉（既有 host 測試不用改）；F´ 殼以參數預設 1／3／1 啟用。
- 部分為 0（會讓某一層沒有保留份額）或總和 > 255 → 拒絕（回 false、保留舊設定、不動任何狀態）。被拒絕時 F´ 殼發事件 `ShareConfigRejected(p0Share, p1Share, p2Share)`（warning low；同一組值只發一次），保留原設定。總和用 `uint16_t` 計算（`uint8_t` 會溢位：`100+100+100` 會變 44）。
- 份額只在「分層已啟用（`tiersEnabled()`）且份額已啟用（`sharesEnabled()`）」時生效；份額已設但分層關閉時，行為是舊的嚴格優先（份額只存著、不生效）。

#### 份額週期與挑選
- 份額週期只在 tier1 內部，週期長 `S ＝ s0 + s1 + s2`（預設 5）；位置 `m_sharePos ∈ [0, S)`；格子排列 `[P0 × s0][P1 × s1][P2 × s2]`，位置所在格子的優先層叫**擁有者（owner）**。
- 給定 `m_sharePos`：
  1. **owner 有幀**（任何 type）→ 送 owner 的一幀。
  2. **owner 空** → **借給 tier1 內其他優先層**：從 `m_lendCursor`（0..2）起依 P0→P1→P2 循環掃描、**跳過 owner**，第一個有幀的優先層拿到這一格；借出後 `m_lendCursor ＝ (拿到者 + 1) % 3`（循環輪流，讓被借出的份額在多個借用者之間平分，而不是永遠給 P0）。
  3. 以上任一步送出一幀（owner 或借用者）→ `m_sharePos ＝ (m_sharePos + 1) % S`（**借出時也前進**）。
  4. tier1 三層全空 → 回 false，`m_sharePos`、`m_lendCursor` 都不動；此時由 `dequeueTiered` 既有流程把 tier1 時槽借給 tier2（`tierEmptySlotLent(0)` 加一、**tier 週期位置 `m_slotPos` 不前進**）——份額位置同樣不前進，與「tier1 時槽被借給 tier2 不前進」一致。
  5. 反過來 tier2 的時槽被借給 tier1（`dequeueTiered` 呼叫 `dequeueFromTier(0)`）：tier1 實際送出一幀，所以份額位置照常前進。
- **為什麼借出要前進**（與 tier1→tier2 不前進不同）：若 owner 空而位置不動，位置會卡在 owner 的格子，後面的優先層只能靠「借」拿到幀，保留份額永遠輪不到——例：P1 閒置時位置卡在 P1 格，P0 灌滿事件會把 P2 餓死，等於 F-4 換個地方重現。tier1 借給 tier2 不前進的理由（保留 tier1 的相位）在 tier 層級仍成立，不受影響。

#### 單一優先層內的挑選
- 把原本 `pickFromTier` 的三步驟（事件類 FIFO → 狀態資料依 apid 輪流 → 其他 FIFO）抽成可重用的 `pickFromRange(firstPri, nPri, cursorSlot, out)`：
  - 舊路徑：`pickFromTier(tier)` ＝ `pickFromRange(tierFirstPri(tier), tierPriCount(tier), tier, out)`，行為逐位元相同。
  - 新路徑：`pickFromPri(p)` ＝ `pickFromRange(p, 1, 2 + p, out)`。
- `m_apidCursor`／`m_apidCursorValid` 由 `[2]` 擴為 `[5]`：索引 0、1 給 tier（舊路徑），2～4 給 P0～P2（份額路徑，每個優先層各自輪流）。
- 狀態資料「只留最新、同優先層依 apid 輪流」不變；檔案（0x03）仍排在同優先層的狀態資料之後。
- 因為事件只在自己那一層內優先：**P2 的事件不再贏過 P1 的狀態資料**（舊行為會）。這是份額生效時的預期變化。

#### 事件被延後計數
- 事件類＝與層內規則相同（`type != 0x01 && type != 0x03`）。
- 每個優先層（P0～P2）一個旗標 `m_evtDelayedMark[3]`＋一個計數 `m_evtDelayed[3]`。
- 在份額路徑每次挑選前（含 owner 空而借出的情況），對每個優先層 `p`：若 `p ≠ 這次送出幀的優先層 q`、`p` 的環內有排隊的事件類幀、**且 p 的份額在本週期已用完**（`m_sharePos >= end_p`，其中 `end_p ＝ s0＋…＋s_p`，即 p 的格子已過），且 `m_evtDelayedMark[p] == false` → 計數加一並設旗標。
- 旗標在該優先層**送出一個事件類幀**時清除（下一個排到隊首的事件才會再被計一次）；`setDepth` 清環時也清旗標；`configureTierShares` 與（啟用分層的）`configureTiers` 成功時清所有旗標（分層關閉期間嚴格優先路徑會直接送出事件、不經份額路徑清旗標，重新啟用時不清會漏計第一次延後）。
- 語意＝「**隊首事件至少被延後過一個發送機會的次數**」（每個事件最多計一次），不是延後的總拍數。計數只在份額生效時累計。
- 讀取：`eventShareDelayed(pri)`（pri 0..2，其餘回 0）、`eventShareDelayedTotal()`；F´ 遙測 `EventShareDelayed`（1 Hz）。

#### 計數與診斷（份額）
- `shareSent(pri)`：份額路徑下，各優先層送出的幀數（含借用）。
- `shareLent(pri)`：各優先層「擁有的格子被借給別層」的次數。
- `eventShareDelayed(pri)`／`eventShareDelayedTotal()`：見上。
- 份額計數只走 F´ 遙測，**不進** 48 B 佇列統計幀（版面凍結；若要地面看到每優先層的延後數，需另案調整統計幀版面，會動 ICD）。
- 單位是「幀」不是「空中時間」；份額不補償大幀（相機在 tier2，不影響 tier1 內份額）。

### 計數與診斷
- 逐 apid 計數表（最多 `kMaxApidStats = 16` 個 apid，滿了歸入「其他」一格）：`enqueued`、`sent`、`coalesced`、`droppedFull`、`rejected`；`apidStats(index, out)` 讀取。
- **計數語意**：
  - `enqueued` ＝ 被接受進佇列的幀數，**含**被同 apid 覆蓋的（每次 `enqueue` 成功都 +1）。
  - `coalesced` ＝ 其中被後一幀原位覆蓋的次數。
  - 不變式：`enqueued ＝ sent ＋ coalesced ＋ 目前仍在排隊 ＋（被 flush 的，若無則 0）`。
  - `droppedFull`、`rejected` 另計，**不含**在 `enqueued` 內。
  - 例：同 apid 連灌 3 次 → `enqueued = 3`、`coalesced = 2`、`sent = 1`（送出後排隊 0）。
- `rejectMalformed()`：長度不足／過長／apid 超過 11 bit 的幀；F´ 殼在 `comIn_handler` 收到畸形幀時呼叫 `noteMalformed()` 計數。
- `tierSent(tier)`、`tierEmptySlotLent(tier)`。
- F´ 遙測：`RejectMalformed`、`Tier1Sent`、`Tier2Sent`、`LastDropApid`、`LastDropCount`、`EventShareDelayed`；事件 `ApidDrop`（warning low，沿用 1 次／100 tick 節流）、`ShareConfigRejected`（warning low，同一組值只發一次）。

### 逐 apid 丟包事件（`ApidDrop`／`LastDropApid`／`LastDropCount`）
- 每次「滿丟」（`enqueue` 因該層環滿而拒收）或「拒收」（`noteMalformed` 收到畸形幀）時，Core 記錄 `lastDropApid`／`lastDropCount`（該 apid 的 `droppedFull ＋ rejected` 累計）。
- 事件 `ApidDrop(apid, dropped, rejected)` 沿用 `QueueFullDrop` 的節流：≤1 次／100 tick（第一次立即），到期後由 `tick()` 補發，附該 apid 當下累計。
- 畸形幀讀不到 apid → 以 `apid = 0` 記錄並觸發事件；`rejected` 累計在「其他」格（`apidStats(kMaxApidStats)`）。
- `IComQueueEvents::onApidDrop` 為**非純虛擬**（預設空實作），既有 sink 不需改。
- F´ 殼：`onApidDrop` → `log_WARNING_LO_ApidDrop`；`writeTlm` 寫 `LastDropApid`／`LastDropCount`（1 Hz）。

### 佇列統計幀
- `ComQueue` 每 `statsPeriod_ticks`（預設 500 拍＝5 s）自組一幀佇列統計，直接 `enqueue` 到自己的 P3；不需要新埠、不動拓樸；tier2 保底時槽保證它送得出去。
- 週期在 `loadParams()` 讀入成員 `m_statsPeriod` 一次，`run_handler` 不再每拍 `paramGet`。
- 邏輯封包：`type = 0x01`、`source = 0x01`（DS）、`apid = kApidQueueStats = 0x031`（**待首席對照 `TELEMETRY_EVENT_DICTIONARY.md` 確認**）、`seq` 為此 apid 自己的計數、`t_s` 取 `getTime()`。
- 酬載（大端 **48 B**，由 Core 純函式 `buildStatsPayload()` 產生；需求文字「40 B」為筆誤，欄位加總為 48 B，空中幀 70 B ＝ 18 標頭＋48 酬載＋4 尾）：
  - 偏移 0..4：5×U8 各層 hwm
  - 偏移 5..9：5×U8 各層 depth
  - 偏移 10..11：U16 保留
  - 偏移 12..31：5×U32 各層 dropCount
  - 偏移 32..35：U32 `rejectMalformed`
  - 偏移 36..39：U32 `tier1Sent`
  - 偏移 40..43：U32 `tier2Sent`
  - 偏移 44..47：U32 `coalesceTotal`
- 地面看缺口的前提：seq 一律在入列前由來源編（TlmSend 每個 apid 一個計數），ComQueue 丟的幀就會在地面留下缺口；不要在 ComQueue、Framer 或鏈路驅動內重新編 seq。
