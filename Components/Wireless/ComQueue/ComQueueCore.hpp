// ComQueueCore：無線下行優先佇列（與 F´ 無關，可在 host 測試）
// 規則：不 sleep、不讀系統時間；每個 run 最多推進 maxPktsPerRun 幀（≥1）。
// P0..P4：全層滿丟最新（拒收新幀並計數）。EVT_QUEUE_FULL_DROP ≤1 次／100 tick（附累計數）。
// 只留最新（latest-only）：登記的 (層, apid) 在該層最多排一幀，新幀覆蓋尚未送出的舊幀（例：P0 的 GNSS fix）。
// 分層排程（Issue #64）：configureTiers(tier1Slots, tier2Slots) 啟用後
//   tier1＝P0..P2、tier2＝P3..P4；每個「發送機會」依時槽輪替，擁有層空則借給另一層（工作守恆）。
//   分層啟用時：狀態資料（type==0x01）自動只留最新（不需 setLatestOnly）、同層依 apid 輪流、
//   事件（type==0x02）保證送達（FIFO、不合併、層內先於狀態資料）。
//   configureTiers(0,0)＝舊行為（嚴格優先＋登記制只留最新）。
// tier1 內份額（Issue #64 後續 F-4）：configureTierShares(p0,p1,p2) 啟用後，
//   tier1 內再按 P0:P1:P2 保留份額（預設 1:3:1）；事件仍優先、仍保證送達，但只在自己那一層的份額內優先。
//   份額週期長 S＝s0+s1+s2，格子排列 [P0×s0][P1×s1][P2×s2]；owner 空則借給 tier1 內其他層（循環輪流）。
//   (0,0,0)＝關閉（行為與舊版完全一致）；部分為 0 或總和 > 255 會被拒絕並保留舊設定。
// 計數語意（逐 apid 統計，Issue #64）：
//   enqueued ＝ 被接受進佇列的幀數，含被同 apid 覆蓋的（每次 enqueue 成功都 +1）。
//   coalesced ＝ 其中被後一幀原位覆蓋的次數。
//   不變式：enqueued ＝ sent ＋ coalesced ＋ 目前仍在排隊 ＋（被 flush 的，若無則 0）。
//   droppedFull、rejected 另計，不含在 enqueued 內。
// 逐 apid 丟包事件（Issue #64 §2.4）：每次滿丟／拒收記錄 lastDropApid／lastDropCount，
//   並沿用 flushDropEvent 的 ≤1 次／100 tick 節流呼叫 onApidDrop（附該 apid 累計 droppedFull／rejected）。
//   注意：onApidDrop 為獨立回呼，不經 m_event／takeEvent 傳遞（takeEvent 語意維持不變）。
// 執行緒安全：F´ 殼以 guarded comIn 持元件 mutex；Core 本身無鎖、無阻塞，
// 呼叫端須在同一把 mutex 下呼叫 enqueue／runEmit（host 測試用 std::mutex 模擬）。
#ifndef WIRELESS_COMQUEUECORE_HPP
#define WIRELESS_COMQUEUECORE_HPP

#include <cstdint>

namespace Components {

enum class ComPriority : uint8_t { P0 = 0, P1 = 1, P2 = 2, P3 = 3, P4 = 4, NUM = 5 };

enum class ComQueueEvent : uint8_t {
  NONE = 0,
  QUEUE_FULL_DROP = 1,
  HIGH_WATER = 2,
  //! 逐 apid 丟包事件（Issue #64；既有值不動）。
  //! 保留列舉值以維持 ABI／文件一致，但**不**經 takeEvent 輸出（見 noteApidDrop）。
  APID_DROP = 3,
};

struct ComFrame {
  uint8_t type = 0;
  uint16_t apid = 0;
  uint32_t len = 0;
  uint8_t data[256]{};
};

class IComQueueEvents {
 public:
  virtual ~IComQueueEvents() = default;
  virtual void onQueueFullDrop(ComPriority p, uint32_t dropCount) = 0;
  //! 逐 apid 丟包／拒收（Issue #64）。預設空實作，避免破壞既有 sink。
  //! dropped／rejected 為該 apid 的累計值；apid 讀不到的畸形幀用 0。
  virtual void onApidDrop(uint16_t apid, uint32_t dropped, uint32_t rejected) {
    (void)apid;
    (void)dropped;
    (void)rejected;
  }
  //! configureTiers 被拒絕（只有一邊是 0，或總和超過 255）：保留原設定。
  //! 同一組被拒絕的值只回呼一次（參數逐個重載時不洗版）；預設空實作。
  virtual void onTierConfigRejected(uint8_t tier1Slots, uint8_t tier2Slots) {
    (void)tier1Slots;
    (void)tier2Slots;
  }
  //! configureTierShares 被拒絕（部分為 0，或總和超過 255）：保留原設定。
  //! 同一組被拒絕的值只回呼一次；預設空實作（不破壞既有 sink）。
  virtual void onShareConfigRejected(uint8_t p0Share, uint8_t p1Share, uint8_t p2Share) {
    (void)p0Share;
    (void)p1Share;
    (void)p2Share;
  }
};

class ComQueueCore {
 public:
  static constexpr uint8_t kMaxDepth = 16;
  static constexpr uint32_t kDropEventPeriodTicks = 100;  // 1 s @ rg100Hz
  static constexpr uint8_t kDefaultMaxPktsPerRun = 4;
  static constexpr uint8_t kMaxLatestOnly = 4;

  //! 逐 apid 統計表上限；滿了歸入「其他」一格（index == kMaxApidStats）
  static constexpr uint8_t kMaxApidStats = 16;
  //! 佇列統計酬載長度（大端，見 buildStatsPayload）。
  //! 欄位加總：5+5+2+20+4+4+4+4 ＝ 48 B（需求文字「40 B」為筆誤；
  //! 空中幀 70 B ＝ 18 標頭＋48 酬載＋4 尾）。
  static constexpr uint8_t kStatsPayloadBytes = 48;
  //! 邏輯封包標頭長度（與 WirelessPkt::kHeaderBytes 一致；此處不引入該標頭）
  static constexpr uint8_t kLogicalHeaderBytes = 18;

  //! 遙測型別（LogicalPacket type 欄位）
  static constexpr uint8_t kTypeTlm = 0x01;
  static constexpr uint8_t kTypeEvt = 0x02;
  //! 檔案分塊（相機等）：層內排在狀態資料之後（不擠掉狀態資料與統計幀）
  static constexpr uint8_t kTypeFile = 0x03;

  //! 逐 apid 計數
  struct ApidStats {
    uint16_t apid = 0;
    uint32_t enqueued = 0;
    uint32_t sent = 0;
    uint32_t coalesced = 0;
    uint32_t droppedFull = 0;
    uint32_t rejected = 0;
  };

  ComQueueCore();

  void setEventSink(IComQueueEvents* sink) { m_events = sink; }

  bool setDepth(ComPriority p, uint8_t depth);

  // maxPktsPerRun ≥ 1；回 false 表示拒收
  bool setMaxPktsPerRun(uint8_t n);
  uint8_t maxPktsPerRun() const { return m_maxPktsPerRun; }

  // 登記 (層, apid) 為只留最新。同組重複登記視為成功；表滿（kMaxLatestOnly）回 false。
  bool setLatestOnly(ComPriority p, uint16_t apid);
  bool isLatestOnly(ComPriority p, uint16_t apid) const;

  // 分層排程設定。兩者皆 0 → 關閉（舊行為）。任一 >0 → 啟用；總時槽數上限 255。
  // 啟用後狀態資料自動只留最新、同層依 apid 輪流、事件保證送達。
  bool configureTiers(uint8_t tier1Slots, uint8_t tier2Slots);
  bool tiersEnabled() const { return m_tiersEnabled; }
  uint8_t tier1Slots() const { return m_tier1Slots; }
  uint8_t tier2Slots() const { return m_tier2Slots; }

  // tier1 內份額設定（Issue #64 後續 F-4）。
  // (0,0,0) → 關閉（接受）；其餘任一為 0 或總和 > 255 → 拒絕（保留舊設定、去重通知）。
  // 有效值：位置歸零、清旗標、不清佇列。份額只在分層啟用時生效。
  bool configureTierShares(uint8_t p0Share, uint8_t p1Share, uint8_t p2Share);
  bool sharesEnabled() const { return m_sharesEnabled; }
  uint8_t tierShare(uint8_t pri) const;
  //! 份額路徑下，各優先層送出的幀數（含借用）
  uint32_t shareSent(uint8_t pri) const;
  //! 各優先層「擁有的格子被借給別層」的次數
  uint32_t shareLent(uint8_t pri) const;
  //! 因份額用完而被延後的事件次數（每優先層；每個事件最多計一次）
  uint32_t eventShareDelayed(uint8_t pri) const;
  uint32_t eventShareDelayedTotal() const;

  // 入列。只留最新且該層已有同 apid 幀：原位覆蓋（保留排隊位置）、回 true、計入 coalesceCount，不算丟包。
  // 其餘：該層滿則拒收新幀、計數、回 false（各層一致）。
  bool enqueue(ComPriority p, const ComFrame& f);

  // 取下一幀：分層啟用時依時槽輪替；否則最高優先層 FIFO 最舊一幀。
  bool dequeue(ComFrame& out);

  // linkBusy 時不推進；否則 dequeue 一幀（單包路徑）。
  bool nextFrame(bool linkBusy, ComFrame& out);

  // rg100Hz run：更新節流後，在 !linkBusy 時最多吐出 maxPktsPerRun 幀到 out[0..)。
  // 回傳實際寫入筆數；永不一次排空超過上限。busy 時回 0。
  uint8_t runEmit(bool linkBusy, ComFrame* out, uint8_t outCap);

  // 僅推進 drop 節流／高水位（不含發送）。
  void tick();

  bool highWater() const { return m_highWater; }
  ComQueueEvent takeEvent();

  uint8_t depth(ComPriority p) const;
  uint8_t count(ComPriority p) const;
  uint8_t hwm(ComPriority p) const;
  uint32_t dropCount(ComPriority p) const;
  uint32_t dropCountTotal() const;
  uint32_t coalesceCount(ComPriority p) const;
  uint32_t queuedTotal() const;

  // ---- 診斷（Issue #64）
  //! 取第 index 筆逐 apid 統計；index < kMaxApidStats 且該格有資料才回 true。
  //! index == kMaxApidStats 為「其他」格（apid 欄位為 0）。
  bool apidStats(uint8_t index, ApidStats& out) const;
  //! 畸形幀總數（長度不足／過長／apid 超過 11 bit）
  uint32_t rejectMalformed() const { return m_rejectMalformed; }
  //! 由 F´ 殼在 comIn 收到畸形幀時呼叫（portNum 僅供除錯，不參與計數）
  void noteMalformed(uint8_t portNum);
  //! 某層已送出的幀數（tier 0＝tier1、1＝tier2；分層關閉時仍累計）
  uint32_t tierSent(uint8_t tier) const;
  //! 某層時槽借給另一層的次數
  uint32_t tierEmptySlotLent(uint8_t tier) const;
  //! 全部 coalesce 次數
  uint32_t coalesceTotal() const;
  //! 最近一次丟包事件的 apid（0＝未記錄）
  uint16_t lastDropApid() const { return m_lastDropApid; }
  //! 最近一次丟包事件的累計數（該 apid 的 droppedFull＋rejected）
  uint32_t lastDropCount() const { return m_lastDropCount; }

  //! 組佇列統計酬載（大端 48 B）；回傳寫入長度，cap 不足回 0。
  //! 版面（偏移）：0..4 5×U8 hwm、5..9 5×U8 depth、10..11 U16 保留、
  //!       12..31 5×U32 dropCount、32..35 U32 rejectMalformed、
  //!       36..39 U32 tier1Sent、40..43 U32 tier2Sent、44..47 U32 coalesceTotal
  uint8_t buildStatsPayload(uint8_t* out, uint8_t cap) const;

 private:
  struct Ring {
    ComFrame buf[kMaxDepth]{};
    uint8_t head = 0;
    uint8_t tail = 0;
    uint8_t count = 0;
    uint8_t depth = kMaxDepth;
    uint8_t hwm = 0;

    void reset();
    bool pushDropNewest(const ComFrame& f);
    bool replaceApid(const ComFrame& f);
    bool pop(ComFrame& out);
    //! 找「apid 游標之後」第一個有排隊的 apid，回傳其索引；沒有回 -1
    int findNextApid(uint16_t afterApid, bool afterValid) const;
    //! 依索引取出（移除）該幀；索引為環內相對位置 0..count-1
    bool popAt(uint8_t relIndex, ComFrame& out);
  };

  void noteDrop(ComPriority p);
  void updateHighWater();
  void flushDropEvent();
  //! 記錄 lastDropApid／lastDropCount 並在節流允許時呼叫 onApidDrop。
  //! 不寫 m_event（takeEvent 語意不變）；節流窗內只回呼一次。
  void noteApidDrop(uint16_t apid);
  //! 節流到期時補發 onApidDrop（由 tick 呼叫）
  void flushApidDropEvent();

  //! 分層：嘗試從指定層（0＝tier1、1＝tier2）取一幀
  bool dequeueFromTier(uint8_t tier, ComFrame& out);
  //! 分層：層內選幀（事件優先 FIFO，其次狀態資料依 apid 輪流，其他 FIFO）
  bool pickFromTier(uint8_t tier, ComFrame& out);
  //! 分層：依時槽取一幀
  bool dequeueTiered(ComFrame& out);
  //! 舊行為：嚴格優先
  bool dequeueStrict(ComFrame& out);

  //! 份額路徑：tier1 內依份額週期挑一幀（owner 優先，owner 空則借給其他層）
  bool pickTier1Shared(ComFrame& out);
  //! 清「事件被延後」旗標（分層設定變更時呼叫）
  void clearEvtDelayedMarks();
  //! 份額路徑：單一優先層內挑一幀（事件 FIFO → 狀態依 apid 輪流 → 其他 FIFO）
  bool pickFromPri(uint8_t pri, ComFrame& out);
  //! 通用：在 [firstPri, firstPri+nPri) 內挑一幀；cursorSlot 指定 apid 游標格
  bool pickFromRange(uint8_t firstPri, uint8_t nPri, uint8_t cursorSlot, ComFrame& out);

  //! 逐 apid 統計：找格（必要時配置），回傳索引
  uint8_t statsSlot(uint16_t apid);
  void statsEnqueued(uint16_t apid);
  void statsSent(uint16_t apid);
  void statsCoalesced(uint16_t apid);
  void statsDropped(uint16_t apid);
  void statsRejected(uint16_t apid);
  //! 讀取某 apid 的累計 droppedFull／rejected（找不到回 0）
  void apidDropTotals(uint16_t apid, uint32_t& dropped, uint32_t& rejected) const;

  Ring m_ring[static_cast<uint8_t>(ComPriority::NUM)]{};
  bool m_highWater = false;
  ComQueueEvent m_event = ComQueueEvent::NONE;
  IComQueueEvents* m_events = nullptr;
  uint8_t m_maxPktsPerRun = kDefaultMaxPktsPerRun;

  struct LatestOnlyKey {
    ComPriority pri = ComPriority::P0;
    uint16_t apid = 0;
  };
  LatestOnlyKey m_latestOnly[kMaxLatestOnly]{};
  uint8_t m_latestOnlyN = 0;
  uint32_t m_coalesce[static_cast<uint8_t>(ComPriority::NUM)]{};

  uint32_t m_dropTotal[static_cast<uint8_t>(ComPriority::NUM)]{};
  uint32_t m_dropSinceEmit[static_cast<uint8_t>(ComPriority::NUM)]{};
  uint32_t m_tickCount = 0;
  uint32_t m_lastDropEmitTick = 0;
  bool m_hasEmittedDrop = false;
  bool m_pendingDropEvent = false;
  ComPriority m_pendingDropPri = ComPriority::P0;

  //! 逐 apid 丟包事件（Issue #64 §2.4）。獨立於 m_event，不經 takeEvent。
  uint16_t m_lastDropApid = 0;
  uint32_t m_lastDropCount = 0;
  bool m_pendingApidDrop = false;
  uint16_t m_pendingApidDropApid = 0;
  uint32_t m_lastApidDropEmitTick = 0;
  bool m_hasEmittedApidDrop = false;

  // ---- 分層排程
  bool m_tiersEnabled = false;
  uint8_t m_tier1Slots = 0;
  uint8_t m_tier2Slots = 0;
  bool m_tierRejValid = false;  //! 上一次被拒絕的設定（去重用）
  uint8_t m_tierRejA = 0;
  uint8_t m_tierRejB = 0;
  uint8_t m_slotPos = 0;  //! 下一個發送機會落在週期內第幾格
  //! 每層「上次送到哪個 apid」；索引 0、1 給 tier（舊路徑），2～4 給 P0～P2（份額路徑）
  uint16_t m_apidCursor[5]{};
  bool m_apidCursorValid[5]{};
  uint32_t m_tierSent[2]{};
  uint32_t m_tierLent[2]{};

  // ---- tier1 內份額（Issue #64 後續 F-4）
  bool m_sharesEnabled = false;
  uint8_t m_share[3]{};       //! P0／P1／P2 保留份額
  uint8_t m_sharePos = 0;     //! 份額週期內位置 [0, S)
  uint8_t m_lendCursor = 0;   //! 借出掃描起點（0..2）
  bool m_shareRejValid = false;  //! 上一次被拒絕的份額設定（去重用）
  uint8_t m_shareRejA = 0;
  uint8_t m_shareRejB = 0;
  uint8_t m_shareRejC = 0;
  uint32_t m_shareSent[3]{};
  uint32_t m_shareLent[3]{};
  uint32_t m_evtDelayed[3]{};
  bool m_evtDelayedMark[3]{};

  // ---- 逐 apid 統計
  ApidStats m_apidStats[kMaxApidStats]{};
  bool m_apidUsed[kMaxApidStats]{};
  uint8_t m_apidN = 0;
  ApidStats m_apidOther{};
  uint32_t m_rejectMalformed = 0;
};

}  // namespace Components
#endif
