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
  return true;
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

bool ComQueueCore::pickFromTier(uint8_t tier, ComFrame& out) {
  const uint8_t first = tierFirstPri(tier);
  const uint8_t n = tierPriCount(tier);

  // 1) 事件優先：層內所有 EVT 依 FIFO（層號小者先）
  for (uint8_t k = 0; k < n; ++k) {
    Ring& r = m_ring[first + k];
    for (uint8_t i = 0; i < r.count; ++i) {
      const ComFrame& slot = r.buf[(r.head + i) % kMaxDepth];
      // 保證送達類：事件，以及 CMD／ACK 等其他非狀態、非檔案的幀（Review #64：原本只認 EVT，
      // 其他 type 會被狀態資料餓死）
      if (slot.type != kTypeTlm && slot.type != kTypeFile) {
        (void)r.popAt(i, out);
        return true;
      }
    }
  }

  // 2) 狀態資料：依 apid 輪流（游標之後找下一個有排隊的 apid）
  {
    const uint16_t cursor = m_apidCursor[tier];
    const bool cursorValid = m_apidCursorValid[tier];
    // 收集層內所有 TLM 幀的 (層號, 環內索引, apid)，找游標之後最小 apid
    bool found = false;
    uint16_t bestApid = 0;
    uint8_t bestPri = 0;
    uint8_t bestRel = 0;
    for (uint8_t k = 0; k < n; ++k) {
      Ring& r = m_ring[first + k];
      for (uint8_t i = 0; i < r.count; ++i) {
        const ComFrame& slot = r.buf[(r.head + i) % kMaxDepth];
        if (slot.type != kTypeTlm) continue;
        const bool after = (!cursorValid) || (slot.apid > cursor);
        if (!after) continue;
        if (!found || slot.apid < bestApid) {
          found = true;
          bestApid = slot.apid;
          bestPri = static_cast<uint8_t>(first + k);
          bestRel = i;
        }
      }
    }
    if (!found && cursorValid) {
      // 繞回：找最小 apid（含游標本身）
      for (uint8_t k = 0; k < n; ++k) {
        Ring& r = m_ring[first + k];
        for (uint8_t i = 0; i < r.count; ++i) {
          const ComFrame& slot = r.buf[(r.head + i) % kMaxDepth];
          if (slot.type != kTypeTlm) continue;
          if (!found || slot.apid < bestApid) {
            found = true;
            bestApid = slot.apid;
            bestPri = static_cast<uint8_t>(first + k);
            bestRel = i;
          }
        }
      }
    }
    if (found) {
      (void)m_ring[bestPri].popAt(bestRel, out);
      m_apidCursor[tier] = out.apid;
      m_apidCursorValid[tier] = true;
      return true;
    }
  }

  // 3) 其他 type：FIFO（層號小者先）
  for (uint8_t k = 0; k < n; ++k) {
    if (m_ring[first + k].pop(out)) return true;
  }
  return false;
}

bool ComQueueCore::dequeueFromTier(uint8_t tier, ComFrame& out) {
  if (!pickFromTier(tier, out)) return false;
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
