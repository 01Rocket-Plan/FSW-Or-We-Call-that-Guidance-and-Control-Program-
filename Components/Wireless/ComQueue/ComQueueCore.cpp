#include "ComQueueCore.hpp"

namespace Components {

namespace {
//! 分層：P0..P2 為 tier1、P3..P4 為 tier2
inline uint8_t tierOf(ComPriority p) {
  return (static_cast<uint8_t>(p) <= static_cast<uint8_t>(ComPriority::P2)) ? 0u : 1u;
}
//! 分層：tier 的第一層與層數
inline uint8_t tierFirstPri(uint8_t tier) {
  return (tier == 0) ? static_cast<uint8_t>(ComPriority::P0) : static_cast<uint8_t>(ComPriority::P3);
}
inline uint8_t tierPriCount(uint8_t tier) { return (tier == 0) ? 3u : 2u; }
//! 保證送達類：事件，以及 CMD／ACK 等其他非狀態、非檔案的幀
//! （Review #64：原本只認 EVT，其他 type 會被狀態資料餓死）
inline bool isGuaranteedType(uint8_t type) {
  return (type != ComQueueCore::kTypeTlm) && (type != ComQueueCore::kTypeFile);
}
}  // namespace

void ComQueueCore::Ring::reset() {
  head = 0;
  tail = 0;
  count = 0;
  hwm = 0;
}

bool ComQueueCore::Ring::pushDropNewest(const ComFrame& f) {
  if (count >= depth) {
    (void)f;
    return true;
  }
  buf[tail] = f;
  tail = static_cast<uint8_t>((tail + 1) % kMaxDepth);
  ++count;
  if (count > hwm) hwm = count;
  return false;
}

bool ComQueueCore::Ring::replaceApid(const ComFrame& f) {
  for (uint8_t i = 0; i < count; ++i) {
    ComFrame& slot = buf[(head + i) % kMaxDepth];
    if (slot.apid == f.apid) {
      slot = f;
      return true;
    }
  }
  return false;
}

bool ComQueueCore::Ring::pop(ComFrame& out) {
  if (count == 0) return false;
  out = buf[head];
  head = static_cast<uint8_t>((head + 1) % kMaxDepth);
  --count;
  return true;
}

int ComQueueCore::Ring::findNextApid(uint16_t afterApid, bool afterValid) const {
  if (count == 0) return -1;
  // 先找「游標之後」的第一個；找不到再從頭繞一圈（游標本身最後才考慮）
  bool foundAfter = false;
  int firstAny = -1;
  for (uint8_t i = 0; i < count; ++i) {
    const ComFrame& slot = buf[(head + i) % kMaxDepth];
    if (firstAny < 0) firstAny = static_cast<int>(i);
    if (!afterValid) continue;
    if (slot.apid > afterApid) {
      foundAfter = true;
      return static_cast<int>(i);
    }
  }
  if (foundAfter) return -1;
  return firstAny;
}

bool ComQueueCore::Ring::popAt(uint8_t relIndex, ComFrame& out) {
  if (relIndex >= count) return false;
  const uint8_t abs = static_cast<uint8_t>((head + relIndex) % kMaxDepth);
  out = buf[abs];
  // 把 abs 之後的元素往前搬一格（環內搬移，count ≤ 16）
  uint8_t idx = abs;
  for (uint8_t k = relIndex; k + 1 < count; ++k) {
    const uint8_t next = static_cast<uint8_t>((idx + 1) % kMaxDepth);
    buf[idx] = buf[next];
    idx = next;
  }
  tail = idx;
  --count;
  return true;
}

ComQueueCore::ComQueueCore() {
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) {
    m_ring[i].reset();
    m_ring[i].depth = kMaxDepth;
  }
}

bool ComQueueCore::setDepth(ComPriority p, uint8_t depth) {
  const uint8_t idx = static_cast<uint8_t>(p);
  if (idx >= static_cast<uint8_t>(ComPriority::NUM)) return false;
  if (depth < 1 || depth > kMaxDepth) return false;
  Ring& r = m_ring[idx];
  r.reset();
  r.depth = depth;
  // 清環時一併清「事件被延後」旗標（Issue #64 後續 F-4 §2.4）
  if (idx < 3) m_evtDelayedMark[idx] = false;
  return true;
}

bool ComQueueCore::setMaxPktsPerRun(uint8_t n) {
  if (n < 1) return false;
  m_maxPktsPerRun = n;
  return true;
}

bool ComQueueCore::configureTiers(uint8_t tier1Slots, uint8_t tier2Slots) {
  if (tier1Slots == 0 && tier2Slots == 0) {
    m_tiersEnabled = false;
    m_tier1Slots = 0;
    m_tier2Slots = 0;
    m_slotPos = 0;
    m_tierRejValid = false;
    return true;
  }
  // 只有一邊是 0 會讓另一層永遠拿不到保留時槽（例：(0,5) 時 tier1 只剩借用）→ 拒絕，維持原設定
  const uint16_t total = static_cast<uint16_t>(tier1Slots) + static_cast<uint16_t>(tier2Slots);
  if (tier1Slots == 0 || tier2Slots == 0 || total > 255) {
    // 同一組被拒絕的值只通知一次（F´ 參數逐個重載會重複呼叫）
    if (!m_tierRejValid || m_tierRejA != tier1Slots || m_tierRejB != tier2Slots) {
      m_tierRejValid = true;
      m_tierRejA = tier1Slots;
      m_tierRejB = tier2Slots;
      if (m_events != nullptr) m_events->onTierConfigRejected(tier1Slots, tier2Slots);
    }
    return false;
  }
  m_tierRejValid = false;
  m_tiersEnabled = true;
  m_tier1Slots = tier1Slots;
  m_tier2Slots = tier2Slots;
  m_slotPos = 0;
  clearEvtDelayedMarks();
  return true;
}

void ComQueueCore::clearEvtDelayedMarks() {
  // 分層關閉期間舊的嚴格優先路徑會直接送出事件、不經份額路徑清旗標；
  // 殘留的旗標會讓重新啟用後的第一次延後漏計（審查 3）。只在「啟用」時清（關閉時無須清）。
  m_evtDelayedMark[0] = false;
  m_evtDelayedMark[1] = false;
  m_evtDelayedMark[2] = false;
}

bool ComQueueCore::configureTierShares(uint8_t p0Share, uint8_t p1Share, uint8_t p2Share) {
  // (0,0,0) ＝ 關閉（接受）：行為與舊版完全一致
  if (p0Share == 0 && p1Share == 0 && p2Share == 0) {
    m_sharesEnabled = false;
    m_share[0] = 0;
    m_share[1] = 0;
    m_share[2] = 0;
    m_sharePos = 0;
    m_lendCursor = 0;
    m_shareRejValid = false;
    m_evtDelayedMark[0] = false;
    m_evtDelayedMark[1] = false;
    m_evtDelayedMark[2] = false;
    return true;
  }
  // 部分為 0（某層沒有保留份額）或總和 > 255 → 拒絕，保留舊設定
  // 總和用 uint16_t 算（uint8_t 會溢位：100+100+100 會變 44）
  const uint16_t total = static_cast<uint16_t>(p0Share) + static_cast<uint16_t>(p1Share) +
                         static_cast<uint16_t>(p2Share);
  if (p0Share == 0 || p1Share == 0 || p2Share == 0 || total > 255) {
    // 同一組被拒絕的值只通知一次（F´ 參數逐個重載會重複呼叫）
    if (!m_shareRejValid || m_shareRejA != p0Share || m_shareRejB != p1Share ||
        m_shareRejC != p2Share) {
      m_shareRejValid = true;
      m_shareRejA = p0Share;
      m_shareRejB = p1Share;
      m_shareRejC = p2Share;
      if (m_events != nullptr) m_events->onShareConfigRejected(p0Share, p1Share, p2Share);
    }
    return false;
  }
  // 有效值：接受、位置歸零、清被拒絕記錄、清旗標、不清佇列
  m_shareRejValid = false;
  m_sharesEnabled = true;
  m_share[0] = p0Share;
  m_share[1] = p1Share;
  m_share[2] = p2Share;
  m_sharePos = 0;
  m_lendCursor = 0;
  m_evtDelayedMark[0] = false;
  m_evtDelayedMark[1] = false;
  m_evtDelayedMark[2] = false;
  return true;
}

uint8_t ComQueueCore::tierShare(uint8_t pri) const {
  if (pri > 2) return 0;
  return m_share[pri];
}

uint32_t ComQueueCore::shareSent(uint8_t pri) const {
  if (pri > 2) return 0;
  return m_shareSent[pri];
}

uint32_t ComQueueCore::shareLent(uint8_t pri) const {
  if (pri > 2) return 0;
  return m_shareLent[pri];
}

uint32_t ComQueueCore::eventShareDelayed(uint8_t pri) const {
  if (pri > 2) return 0;
  return m_evtDelayed[pri];
}

uint32_t ComQueueCore::eventShareDelayedTotal() const {
  return m_evtDelayed[0] + m_evtDelayed[1] + m_evtDelayed[2];
}

bool ComQueueCore::setLatestOnly(ComPriority p, uint16_t apid) {
  if (static_cast<uint8_t>(p) >= static_cast<uint8_t>(ComPriority::NUM)) return false;
  if (isLatestOnly(p, apid)) return true;
  if (m_latestOnlyN >= kMaxLatestOnly) return false;
  m_latestOnly[m_latestOnlyN].pri = p;
  m_latestOnly[m_latestOnlyN].apid = apid;
  ++m_latestOnlyN;
  return true;
}

bool ComQueueCore::isLatestOnly(ComPriority p, uint16_t apid) const {
  for (uint8_t i = 0; i < m_latestOnlyN; ++i) {
    if (m_latestOnly[i].pri == p && m_latestOnly[i].apid == apid) return true;
  }
  return false;
}

// ---- 逐 apid 統計

uint8_t ComQueueCore::statsSlot(uint16_t apid) {
  for (uint8_t i = 0; i < m_apidN; ++i) {
    if (m_apidUsed[i] && m_apidStats[i].apid == apid) return i;
  }
  if (m_apidN < kMaxApidStats) {
    const uint8_t idx = m_apidN;
    m_apidStats[idx] = ApidStats{};
    m_apidStats[idx].apid = apid;
    m_apidUsed[idx] = true;
    ++m_apidN;
    return idx;
  }
  return kMaxApidStats;  // 其他
}

void ComQueueCore::statsEnqueued(uint16_t apid) {
  const uint8_t i = statsSlot(apid);
  if (i < kMaxApidStats) {
    ++m_apidStats[i].enqueued;
  } else {
    ++m_apidOther.enqueued;
  }
}

void ComQueueCore::statsSent(uint16_t apid) {
  const uint8_t i = statsSlot(apid);
  if (i < kMaxApidStats) {
    ++m_apidStats[i].sent;
  } else {
    ++m_apidOther.sent;
  }
}

void ComQueueCore::statsCoalesced(uint16_t apid) {
  const uint8_t i = statsSlot(apid);
  if (i < kMaxApidStats) {
    ++m_apidStats[i].coalesced;
  } else {
    ++m_apidOther.coalesced;
  }
}

void ComQueueCore::statsDropped(uint16_t apid) {
  const uint8_t i = statsSlot(apid);
  if (i < kMaxApidStats) {
    ++m_apidStats[i].droppedFull;
  } else {
    ++m_apidOther.droppedFull;
  }
}

void ComQueueCore::statsRejected(uint16_t apid) {
  const uint8_t i = statsSlot(apid);
  if (i < kMaxApidStats) {
    ++m_apidStats[i].rejected;
  } else {
    ++m_apidOther.rejected;
  }
}

void ComQueueCore::apidDropTotals(uint16_t apid, uint32_t& dropped, uint32_t& rejected) const {
  dropped = 0;
  rejected = 0;
  for (uint8_t i = 0; i < m_apidN; ++i) {
    if (m_apidUsed[i] && m_apidStats[i].apid == apid) {
      dropped = m_apidStats[i].droppedFull;
      rejected = m_apidStats[i].rejected;
      return;
    }
  }
  // 不在表內：可能落在「其他」格（apid 0 的畸形幀也走這裡）
  if (apid == 0) {
    dropped = m_apidOther.droppedFull;
    rejected = m_apidOther.rejected;
  }
}

bool ComQueueCore::apidStats(uint8_t index, ApidStats& out) const {
  if (index < kMaxApidStats) {
    if (!m_apidUsed[index]) return false;
    out = m_apidStats[index];
    return true;
  }
  if (index == kMaxApidStats) {
    out = m_apidOther;
    out.apid = 0;
    return true;
  }
  return false;
}

void ComQueueCore::noteMalformed(uint8_t portNum) {
  (void)portNum;
  ++m_rejectMalformed;
  // 畸形幀讀不到 apid → 以 0 記錄並觸發逐 apid 事件（§2.4）
  statsRejected(0);
  noteApidDrop(0);
}

uint32_t ComQueueCore::tierSent(uint8_t tier) const {
  if (tier > 1) return 0;
  return m_tierSent[tier];
}

uint32_t ComQueueCore::tierEmptySlotLent(uint8_t tier) const {
  if (tier > 1) return 0;
  return m_tierLent[tier];
}

uint32_t ComQueueCore::coalesceTotal() const {
  uint32_t s = 0;
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) s += m_coalesce[i];
  return s;
}

uint8_t ComQueueCore::buildStatsPayload(uint8_t* out, uint8_t cap) const {
  if (out == nullptr || cap < kStatsPayloadBytes) return 0;
  uint8_t n = 0;
  // 5×U8 hwm（偏移 0..4）
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) out[n++] = m_ring[i].hwm;
  // 5×U8 depth（偏移 5..9）
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) out[n++] = m_ring[i].depth;
  // U16 保留（偏移 10..11）
  out[n++] = 0;
  out[n++] = 0;
  // 5×U32 dropCount（大端，偏移 12..31）
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) {
    const uint32_t v = m_dropTotal[i];
    out[n++] = static_cast<uint8_t>((v >> 24) & 0xFFu);
    out[n++] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    out[n++] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    out[n++] = static_cast<uint8_t>(v & 0xFFu);
  }
  // U32 rejectMalformed（偏移 32..35）
  out[n++] = static_cast<uint8_t>((m_rejectMalformed >> 24) & 0xFFu);
  out[n++] = static_cast<uint8_t>((m_rejectMalformed >> 16) & 0xFFu);
  out[n++] = static_cast<uint8_t>((m_rejectMalformed >> 8) & 0xFFu);
  out[n++] = static_cast<uint8_t>(m_rejectMalformed & 0xFFu);
  // U32 tier1Sent（偏移 36..39）
  out[n++] = static_cast<uint8_t>((m_tierSent[0] >> 24) & 0xFFu);
  out[n++] = static_cast<uint8_t>((m_tierSent[0] >> 16) & 0xFFu);
  out[n++] = static_cast<uint8_t>((m_tierSent[0] >> 8) & 0xFFu);
  out[n++] = static_cast<uint8_t>(m_tierSent[0] & 0xFFu);
  // U32 tier2Sent（偏移 40..43）
  out[n++] = static_cast<uint8_t>((m_tierSent[1] >> 24) & 0xFFu);
  out[n++] = static_cast<uint8_t>((m_tierSent[1] >> 16) & 0xFFu);
  out[n++] = static_cast<uint8_t>((m_tierSent[1] >> 8) & 0xFFu);
  out[n++] = static_cast<uint8_t>(m_tierSent[1] & 0xFFu);
  // U32 coalesceTotal（偏移 44..47）
  const uint32_t ct = coalesceTotal();
  out[n++] = static_cast<uint8_t>((ct >> 24) & 0xFFu);
  out[n++] = static_cast<uint8_t>((ct >> 16) & 0xFFu);
  out[n++] = static_cast<uint8_t>((ct >> 8) & 0xFFu);
  out[n++] = static_cast<uint8_t>(ct & 0xFFu);
  return n;
}

// ---- 丟包事件

void ComQueueCore::noteDrop(ComPriority p) {
  const uint8_t idx = static_cast<uint8_t>(p);
  ++m_dropTotal[idx];
  ++m_dropSinceEmit[idx];
  m_pendingDropEvent = true;
  m_pendingDropPri = p;
  m_event = ComQueueEvent::QUEUE_FULL_DROP;
  if (!m_hasEmittedDrop ||
      (m_tickCount - m_lastDropEmitTick) >= kDropEventPeriodTicks) {
    flushDropEvent();
  }
}

void ComQueueCore::flushDropEvent() {
  if (!m_pendingDropEvent) return;
  const uint8_t idx = static_cast<uint8_t>(m_pendingDropPri);
  const uint32_t n = m_dropSinceEmit[idx];
  uint8_t best = idx;
  uint32_t bestN = n;
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) {
    if (m_dropSinceEmit[i] > bestN) {
      bestN = m_dropSinceEmit[i];
      best = i;
    }
  }
  if (bestN == 0) {
    m_pendingDropEvent = false;
    return;
  }
  if (m_events != nullptr) {
    m_events->onQueueFullDrop(static_cast<ComPriority>(best), bestN);
  }
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) {
    m_dropSinceEmit[i] = 0;
  }
  m_pendingDropEvent = false;
  m_hasEmittedDrop = true;
  m_lastDropEmitTick = m_tickCount;
  m_event = ComQueueEvent::QUEUE_FULL_DROP;
}

// ---- 逐 apid 丟包事件（Issue #64 §2.4）
// 注意：本事件**不**經 m_event／takeEvent 傳遞（takeEvent 語意維持不變，
// 舊測試 test_drop_event_rate_limit 依賴 takeEvent 回 QUEUE_FULL_DROP）。
// 節流與 flushDropEvent 相同：第一次立即，之後 ≥kDropEventPeriodTicks 才再一次；
// 節流窗內只更新 lastDropApid／lastDropCount 與 pending，由 tick() 到期補發。

void ComQueueCore::noteApidDrop(uint16_t apid) {
  // 記錄 lastDropApid／lastDropCount（該 apid 的 droppedFull＋rejected 累計）
  uint32_t dropped = 0;
  uint32_t rejected = 0;
  apidDropTotals(apid, dropped, rejected);
  m_lastDropApid = apid;
  m_lastDropCount = dropped + rejected;

  // 節流窗內：只記 pending，不重複回呼（也不碰 m_event）
  if (m_hasEmittedApidDrop &&
      (m_tickCount - m_lastApidDropEmitTick) < kDropEventPeriodTicks) {
    m_pendingApidDrop = true;
    m_pendingApidDropApid = apid;
    return;
  }

  // 第一次或節流到期：立即回呼一次
  if (m_events != nullptr) {
    m_events->onApidDrop(apid, dropped, rejected);
  }
  m_pendingApidDrop = false;
  m_hasEmittedApidDrop = true;
  m_lastApidDropEmitTick = m_tickCount;
}

void ComQueueCore::flushApidDropEvent() {
  if (!m_pendingApidDrop) return;
  if (m_hasEmittedApidDrop &&
      (m_tickCount - m_lastApidDropEmitTick) < kDropEventPeriodTicks) {
    return;
  }
  uint32_t dropped = 0;
  uint32_t rejected = 0;
  apidDropTotals(m_pendingApidDropApid, dropped, rejected);
  if (m_events != nullptr) {
    m_events->onApidDrop(m_pendingApidDropApid, dropped, rejected);
  }
  m_pendingApidDrop = false;
  m_hasEmittedApidDrop = true;
  m_lastApidDropEmitTick = m_tickCount;
}

// ---- 入列

bool ComQueueCore::enqueue(ComPriority p, const ComFrame& f) {
  const uint8_t idx = static_cast<uint8_t>(p);
  if (idx >= static_cast<uint8_t>(ComPriority::NUM)) return false;
  Ring& r = m_ring[idx];

  // 分層啟用：狀態資料（TLM）自動只留最新；事件（EVT）不合併
  bool latestOnly = isLatestOnly(p, f.apid);
  if (m_tiersEnabled && f.type == kTypeTlm) latestOnly = true;

  // 只留最新：原位覆蓋。計數語意：enqueued 含被覆蓋的，coalesced 為其中被覆蓋次數。
  if (latestOnly && r.replaceApid(f)) {
    ++m_coalesce[idx];
    statsEnqueued(f.apid);
    statsCoalesced(f.apid);
    return true;
  }

  // 全層滿丟最新（P0 是關鍵事件，先發生的不能被後來的擠掉）
  const bool dropped = r.pushDropNewest(f);
  if (dropped) {
    noteDrop(p);
    statsDropped(f.apid);
    noteApidDrop(f.apid);
    updateHighWater();
    return false;
  }
  statsEnqueued(f.apid);
  updateHighWater();
  return true;
}

// ---- 取幀

bool ComQueueCore::dequeue(ComFrame& out) {
  if (m_tiersEnabled) return dequeueTiered(out);
  return dequeueStrict(out);
}

bool ComQueueCore::dequeueStrict(ComFrame& out) {
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) {
    if (m_ring[i].pop(out)) {
      statsSent(out.apid);
      updateHighWater();
      return true;
    }
  }
  return false;
}

bool ComQueueCore::pickFromRange(uint8_t firstPri, uint8_t nPri, uint8_t cursorSlot,
                                 ComFrame& out) {
  // 1) 事件優先：範圍內所有保證送達類依 FIFO（層號小者先）
  for (uint8_t k = 0; k < nPri; ++k) {
    Ring& r = m_ring[firstPri + k];
    for (uint8_t i = 0; i < r.count; ++i) {
      const ComFrame& slot = r.buf[(r.head + i) % kMaxDepth];
      if (isGuaranteedType(slot.type)) {
        (void)r.popAt(i, out);
        return true;
      }
    }
  }

  // 2) 狀態資料：依 apid 輪流（游標之後找下一個有排隊的 apid）
  {
    const uint16_t cursor = m_apidCursor[cursorSlot];
    const bool cursorValid = m_apidCursorValid[cursorSlot];
    // 收集範圍內所有 TLM 幀的 (層號, 環內索引, apid)，找游標之後最小 apid
    bool found = false;
    uint16_t bestApid = 0;
    uint8_t bestPri = 0;
    uint8_t bestRel = 0;
    for (uint8_t k = 0; k < nPri; ++k) {
      Ring& r = m_ring[firstPri + k];
      for (uint8_t i = 0; i < r.count; ++i) {
        const ComFrame& slot = r.buf[(r.head + i) % kMaxDepth];
        if (slot.type != kTypeTlm) continue;
        const bool after = (!cursorValid) || (slot.apid > cursor);
        if (!after) continue;
        if (!found || slot.apid < bestApid) {
          found = true;
          bestApid = slot.apid;
          bestPri = static_cast<uint8_t>(firstPri + k);
          bestRel = i;
        }
      }
    }
    if (!found && cursorValid) {
      // 繞回：找最小 apid（含游標本身）
      for (uint8_t k = 0; k < nPri; ++k) {
        Ring& r = m_ring[firstPri + k];
        for (uint8_t i = 0; i < r.count; ++i) {
          const ComFrame& slot = r.buf[(r.head + i) % kMaxDepth];
          if (slot.type != kTypeTlm) continue;
          if (!found || slot.apid < bestApid) {
            found = true;
            bestApid = slot.apid;
            bestPri = static_cast<uint8_t>(firstPri + k);
            bestRel = i;
          }
        }
      }
    }
    if (found) {
      (void)m_ring[bestPri].popAt(bestRel, out);
      m_apidCursor[cursorSlot] = out.apid;
      m_apidCursorValid[cursorSlot] = true;
      return true;
    }
  }

  // 3) 其他 type：FIFO（層號小者先）
  for (uint8_t k = 0; k < nPri; ++k) {
    if (m_ring[firstPri + k].pop(out)) return true;
  }
  return false;
}

bool ComQueueCore::pickFromTier(uint8_t tier, ComFrame& out) {
  // 舊路徑：cursorSlot 用 tier 索引（0、1），行為與改動前逐位元相同
  return pickFromRange(tierFirstPri(tier), tierPriCount(tier), tier, out);
}

bool ComQueueCore::pickFromPri(uint8_t pri, ComFrame& out) {
  // 份額路徑：單一優先層，cursorSlot 用 2 + pri（P0～P2 各自輪流）
  return pickFromRange(pri, 1, static_cast<uint8_t>(2 + pri), out);
}

bool ComQueueCore::pickTier1Shared(ComFrame& out) {
  // 份額週期長 S＝s0+s1+s2；owner＝m_sharePos 所在格子的優先層
  const uint8_t s0 = m_share[0];
  const uint8_t s1 = m_share[1];
  const uint8_t s2 = m_share[2];
  const uint16_t S = static_cast<uint16_t>(s0) + static_cast<uint16_t>(s1) + static_cast<uint16_t>(s2);
  if (S == 0) return false;
  if (m_sharePos >= S) m_sharePos = 0;

  // owner 判定：格子排列 [P0×s0][P1×s1][P2×s2]
  uint8_t owner = 0;
  if (m_sharePos < s0) {
    owner = 0;
  } else if (m_sharePos < static_cast<uint16_t>(s0) + s1) {
    owner = 1;
  } else {
    owner = 2;
  }

  // 1) owner 有幀 → 送 owner 的一幀
  uint8_t q = owner;
  bool got = pickFromPri(owner, out);
  if (!got) {
    // 2) owner 空 → 借給 tier1 內其他優先層（從 m_lendCursor 起循環掃描、跳過 owner）
    for (uint8_t k = 0; k < 3; ++k) {
      const uint8_t cand = static_cast<uint8_t>((m_lendCursor + k) % 3);
      if (cand == owner) continue;
      if (pickFromPri(cand, out)) {
        q = cand;
        got = true;
        m_lendCursor = static_cast<uint8_t>((cand + 1) % 3);
        ++m_shareLent[owner];
        break;
      }
    }
  }

  if (!got) {
    // 4) tier1 三層全空 → 回 false，m_sharePos／m_lendCursor 都不動
    return false;
  }

  // 事件延後計數（§2.4）：在送出前檢查其他優先層
  // 條件：p ≠ q、p 的環內有排隊的事件類幀、p 的份額在本週期已用完（m_sharePos >= end_p）、
  //       且旗標未設 → 計數加一並設旗標。
  {
    const uint16_t endP0 = s0;
    const uint16_t endP1 = static_cast<uint16_t>(s0) + s1;
    const uint16_t endP2 = static_cast<uint16_t>(s0) + s1 + s2;
    const uint16_t ends[3] = {endP0, endP1, endP2};
    for (uint8_t p = 0; p < 3; ++p) {
      if (p == q) continue;
      if (m_evtDelayedMark[p]) continue;
      if (m_sharePos < ends[p]) continue;  // p 的份額還沒用完
      // p 的環內是否有排隊的事件類幀
      const Ring& r = m_ring[p];
      bool hasEvt = false;
      for (uint8_t i = 0; i < r.count; ++i) {
        const ComFrame& slot = r.buf[(r.head + i) % kMaxDepth];
        if (isGuaranteedType(slot.type)) {
          hasEvt = true;
          break;
        }
      }
      if (hasEvt) {
        ++m_evtDelayed[p];
        m_evtDelayedMark[p] = true;
      }
    }
  }

  // 送出的是事件類幀 → 清除該優先層的旗標（下一個排到隊首的事件才會再被計一次）
  if (isGuaranteedType(out.type)) {
    m_evtDelayedMark[q] = false;
  }

  // 3) 送出一幀（owner 或借用者）→ 份額位置前進（借出時也前進）
  m_sharePos = static_cast<uint8_t>((m_sharePos + 1) % S);
  ++m_shareSent[q];
  return true;
}

bool ComQueueCore::dequeueFromTier(uint8_t tier, ComFrame& out) {
  bool got = false;
  if (tier == 0 && m_tiersEnabled && m_sharesEnabled) {
    // 份額生效：tier1 走份額路徑
    got = pickTier1Shared(out);
  } else {
    got = pickFromTier(tier, out);
  }
  if (!got) return false;
  ++m_tierSent[tier];
  statsSent(out.apid);
  updateHighWater();
  return true;
}

bool ComQueueCore::dequeueTiered(ComFrame& out) {
  const uint16_t total = static_cast<uint16_t>(m_tier1Slots) + static_cast<uint16_t>(m_tier2Slots);
  if (total == 0) return dequeueStrict(out);
  if (m_slotPos >= total) m_slotPos = 0;

  const uint8_t owner = (m_slotPos < m_tier1Slots) ? 0u : 1u;
  const uint8_t other = (owner == 0) ? 1u : 0u;

  // 擁有層有東西 → 給它；否則借給另一層（工作守恆）
  if (dequeueFromTier(owner, out)) {
    m_slotPos = static_cast<uint8_t>((m_slotPos + 1) % total);
    return true;
  }
  if (dequeueFromTier(other, out)) {
    ++m_tierLent[owner];
    // Review #64：tier1 的時槽被借走時「不前進」。否則 tier1 資料稀疏（5 Hz 核心打包）時，
    // 借給相機的幀會把 tier1 的時槽燒光，tier2 的保留時槽就隨機落在 tier1 資料剛到的時刻，
    // 連續兩個長幀的等待超過 200 ms，核心打包被下一包覆蓋（模擬：60 s 少 10%）。
    // tier2 的時槽被借給 tier1 則照舊前進（tier2 當下沒東西，週期重來）。
    if (owner == 1u) m_slotPos = static_cast<uint8_t>((m_slotPos + 1) % total);
    return true;
  }
  // 兩層都空：時槽不前進（避免空轉把相位吃掉）
  return false;
}

bool ComQueueCore::nextFrame(bool linkBusy, ComFrame& out) {
  if (linkBusy) return false;
  return dequeue(out);
}

uint8_t ComQueueCore::runEmit(bool linkBusy, ComFrame* out, uint8_t outCap) {
  tick();
  if (linkBusy || out == nullptr || outCap == 0) return 0;
  const uint8_t lim = m_maxPktsPerRun < outCap ? m_maxPktsPerRun : outCap;
  uint8_t n = 0;
  while (n < lim) {
    // busy-hold：本 run 假設狀態在呼叫時已就緒；若之後變 busy 由 F´ 殼下次 run 再查
    if (!dequeue(out[n])) break;
    ++n;
  }
  return n;
}

void ComQueueCore::tick() {
  ++m_tickCount;
  if (m_pendingDropEvent &&
      (m_tickCount - m_lastDropEmitTick) >= kDropEventPeriodTicks) {
    flushDropEvent();
  }
  // 逐 apid 丟包事件：節流到期後補發（附該 apid 當下累計）
  flushApidDropEvent();
  updateHighWater();
}

void ComQueueCore::updateHighWater() {
  bool anyHigh = false;
  bool allLow = true;
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) {
    const Ring& r = m_ring[i];
    if (r.depth == 0) continue;
    if (static_cast<uint16_t>(r.count) * 4u >= static_cast<uint16_t>(r.depth) * 3u) {
      anyHigh = true;
    }
    if (static_cast<uint16_t>(r.count) * 2u >= static_cast<uint16_t>(r.depth)) {
      allLow = false;
    }
  }
  if (anyHigh) {
    if (!m_highWater) {
      m_highWater = true;
      m_event = ComQueueEvent::HIGH_WATER;
    }
  } else if (allLow) {
    m_highWater = false;
  }
}

ComQueueEvent ComQueueCore::takeEvent() {
  const ComQueueEvent e = m_event;
  m_event = ComQueueEvent::NONE;
  return e;
}

uint8_t ComQueueCore::depth(ComPriority p) const {
  const uint8_t idx = static_cast<uint8_t>(p);
  if (idx >= static_cast<uint8_t>(ComPriority::NUM)) return 0;
  return m_ring[idx].depth;
}

uint8_t ComQueueCore::count(ComPriority p) const {
  const uint8_t idx = static_cast<uint8_t>(p);
  if (idx >= static_cast<uint8_t>(ComPriority::NUM)) return 0;
  return m_ring[idx].count;
}

uint8_t ComQueueCore::hwm(ComPriority p) const {
  const uint8_t idx = static_cast<uint8_t>(p);
  if (idx >= static_cast<uint8_t>(ComPriority::NUM)) return 0;
  return m_ring[idx].hwm;
}

uint32_t ComQueueCore::dropCount(ComPriority p) const {
  const uint8_t idx = static_cast<uint8_t>(p);
  if (idx >= static_cast<uint8_t>(ComPriority::NUM)) return 0;
  return m_dropTotal[idx];
}

uint32_t ComQueueCore::dropCountTotal() const {
  uint32_t s = 0;
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) s += m_dropTotal[i];
  return s;
}

uint32_t ComQueueCore::coalesceCount(ComPriority p) const {
  const uint8_t idx = static_cast<uint8_t>(p);
  if (idx >= static_cast<uint8_t>(ComPriority::NUM)) return 0;
  return m_coalesce[idx];
}

uint32_t ComQueueCore::queuedTotal() const {
  uint32_t s = 0;
  for (uint8_t i = 0; i < static_cast<uint8_t>(ComPriority::NUM); ++i) s += m_ring[i].count;
  return s;
}

}  // namespace Components
