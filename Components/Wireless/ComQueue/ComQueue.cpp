// ======================================================================
// \title  ComQueue.cpp
// \brief  comQueue F´ 外殼：comIn[層] → Core.enqueue；run → 最多 maxPktsPerRun 幀 → buffOut（framer）。
// ======================================================================
#include "Components/Wireless/ComQueue/ComQueue.hpp"

#include <cstring>

#include "Components/Wireless/Ports/LogicalPacket.hpp"

namespace Components {

ComQueue::ComQueue(const char* compName)
    : ComQueueComponentBase(compName),
      m_core(),
      m_coreLock(),
      m_linkBusy(true),
      m_paramsLoaded(false),
      m_tlmDiv(0),
      m_statsDiv(0),
      m_statsPeriod(0),
      m_statsSeq(0),
      m_txFrame() {
  m_core.setEventSink(this);
}

// F´ 開機逐個呼叫 parameterUpdated（其他參數還沒載完）→ 等 parametersLoaded 一次套
void ComQueue::parameterUpdated(FwPrmIdType) {
  if (m_paramsLoaded) {
    loadParams();
  }
}
void ComQueue::parametersLoaded() {
  m_paramsLoaded = true;
  loadParams();
}

void ComQueue::loadParams() {
  // 注意：Core::setDepth 會清空該層（改深度只在地面做，合約 §3.2「飛行中不改」）
  Fw::ParamValid v;
  Os::ScopeLock lock(m_coreLock);
  (void)m_core.setDepth(ComPriority::P0, this->paramGet_depthP0(v));
  (void)m_core.setDepth(ComPriority::P1, this->paramGet_depthP1(v));
  (void)m_core.setDepth(ComPriority::P2, this->paramGet_depthP2(v));
  (void)m_core.setDepth(ComPriority::P3, this->paramGet_depthP3(v));
  (void)m_core.setDepth(ComPriority::P4, this->paramGet_depthP4(v));
  (void)m_core.setMaxPktsPerRun(this->paramGet_maxPktsPerRun(v));
  // 分層排程：兩者皆 0 → 舊行為（嚴格優先＋登記制只留最新）
  // 被拒絕時 Core 會回呼 onTierConfigRejected → 事件 TierConfigRejected（保留原設定）
  (void)m_core.configureTiers(this->paramGet_tier1Slots(v), this->paramGet_tier2Slots(v));
  // tier1 內份額（Issue #64 後續 F-4）：預設 1/3/1；被拒絕時 Core 回呼 onShareConfigRejected
  // → 事件 ShareConfigRejected（保留原設定）。份額只在分層啟用時生效。
  (void)m_core.configureTierShares(this->paramGet_tier1ShareP0(v), this->paramGet_tier1ShareP1(v),
                                   this->paramGet_tier1ShareP2(v));
  // 統計幀週期：只在這裡讀一次，run_handler 用成員變數（避免每拍 paramGet）
  m_statsPeriod = static_cast<U32>(this->paramGet_statsPeriod_ticks(v));
}

void ComQueue::comIn_handler(FwIndexType portNum, Fw::Buffer& data, const ComCfg::FrameContext&) {
  if (portNum < 0 || portNum >= static_cast<FwIndexType>(ComPriority::NUM)) return;
  const U8* bytes = data.getData();
  const size_t len = static_cast<size_t>(data.getSize());
  if (bytes == nullptr || len < WirelessPkt::kHeaderBytes || len > sizeof(m_txFrame.data)) {
    // 不是 LogicalPacket：丟棄（上游被動同步呼叫，不回收 buffer），但一定要計數
    Os::ScopeLock lock(m_coreLock);
    m_core.noteMalformed(static_cast<uint8_t>(portNum));
    return;
  }
  ComFrame f;
  f.type = bytes[0];
  f.apid = static_cast<uint16_t>((static_cast<uint16_t>(bytes[2]) << 8) | bytes[3]);
  if ((f.apid & 0xF800u) != 0) {
    // Framer 只收 11 bit APID，遲早會被擋；在這裡先計數（RejectMalformed 的定義含「apid 超過 11 bit」）
    Os::ScopeLock lock(m_coreLock);
    m_core.noteMalformed(static_cast<uint8_t>(portNum));
    return;
  }
  f.len = static_cast<uint32_t>(len);
  std::memcpy(f.data, bytes, len);
  Os::ScopeLock lock(m_coreLock);
  (void)m_core.enqueue(static_cast<ComPriority>(portNum), f);  // 滿了 Core 計數＋節流事件
}

void ComQueue::comStatusIn_handler(FwIndexType, Fw::Success& condition) {
  m_linkBusy = (condition != Fw::Success::SUCCESS);
}

void ComQueue::run_handler(FwIndexType, U32) {
  bool have = false;
  {
    Os::ScopeLock lock(m_coreLock);
    have = (m_core.runEmit(m_linkBusy, &m_txFrame, 1) == 1);
  }
  U8 sent = 0;
  while (have) {
    sendFrame();
    ++sent;
    Os::ScopeLock lock(m_coreLock);
    have = (sent < m_core.maxPktsPerRun()) && m_core.nextFrame(m_linkBusy, m_txFrame);
  }
  if (++m_tlmDiv >= kTlmEveryTicks) {
    m_tlmDiv = 0;
    writeTlm();
  }
  // 佇列統計幀：每 statsPeriod_ticks 自組一幀入自己的 P3（週期在 loadParams 讀入）
  if (m_statsPeriod > 0) {
    if (++m_statsDiv >= m_statsPeriod) {
      m_statsDiv = 0;
      Os::ScopeLock lock(m_coreLock);
      enqueueQueueStats();
    }
  }
}

void ComQueue::enqueueQueueStats() {
  // 呼叫端已持 m_coreLock
  // 酬載 48 B（kStatsPayloadBytes）；LogicalPacket 總長 18＋48＝66 B ≤ kMaxPayload 225、≤ 256
  uint8_t payload[ComQueueCore::kStatsPayloadBytes]{};
  const uint8_t plen = m_core.buildStatsPayload(payload, sizeof(payload));
  if (plen == 0) return;

  WirelessPkt::Header h;
  h.type = ComQueueCore::kTypeTlm;
  h.source = kQueueStatsSource;
  h.apid = kApidQueueStats;
  h.seq = m_statsSeq++;
  h.bootCount = 0;
  h.t_s = static_cast<double>(this->getTime().getSeconds()) +
          static_cast<double>(this->getTime().getUSeconds()) * 1e-6;
  h.valid = true;

  ComFrame f;
  f.type = h.type;
  f.apid = h.apid;
  const size_t total = WirelessPkt::encode(h, payload, plen, f.data, sizeof(f.data));
  if (total == 0) return;
  f.len = static_cast<uint32_t>(total);
  (void)m_core.enqueue(ComPriority::P3, f);
}

void ComQueue::sendFrame() {
  if (!this->isConnected_buffOut_OutputPort(0)) return;
  Fw::Buffer b(m_txFrame.data, static_cast<Fw::Buffer::SizeType>(m_txFrame.len));
  ComCfg::FrameContext ctx;  // 本鏈的標頭欄位都在 LogicalPacket 裡，context 用預設值
  this->buffOut_out(0, b, ctx);
}

void ComQueue::writeTlm() {
  Os::ScopeLock lock(m_coreLock);
  this->tlmWrite_QueueHwmP0(m_core.hwm(ComPriority::P0));
  this->tlmWrite_QueueHwmP1(m_core.hwm(ComPriority::P1));
  this->tlmWrite_QueueHwmP2(m_core.hwm(ComPriority::P2));
  this->tlmWrite_QueueHwmP3(m_core.hwm(ComPriority::P3));
  this->tlmWrite_QueueHwmP4(m_core.hwm(ComPriority::P4));
  this->tlmWrite_DropCountTotal(m_core.dropCountTotal());
  this->tlmWrite_HighWater(m_core.highWater() ? 1 : 0);
  // Issue #64 新增遙測
  this->tlmWrite_RejectMalformed(m_core.rejectMalformed());
  this->tlmWrite_Tier1Sent(m_core.tierSent(0));
  this->tlmWrite_Tier2Sent(m_core.tierSent(1));
  this->tlmWrite_LastDropApid(m_core.lastDropApid());
  this->tlmWrite_LastDropCount(m_core.lastDropCount());
  // Issue #64 後續 F-4：事件因份額用完而被延後的總次數
  this->tlmWrite_EventShareDelayed(m_core.eventShareDelayedTotal());
}

void ComQueue::onQueueFullDrop(ComPriority p, uint32_t dropCount) {
  this->log_WARNING_LO_QueueFullDrop(static_cast<ComQueuePriority::T>(static_cast<U8>(p)), dropCount);
}

void ComQueue::onTierConfigRejected(uint8_t tier1Slots, uint8_t tier2Slots) {
  this->log_WARNING_LO_TierConfigRejected(tier1Slots, tier2Slots);
}

void ComQueue::onApidDrop(uint16_t apid, uint32_t dropped, uint32_t rejected) {
  this->log_WARNING_LO_ApidDrop(apid, dropped, rejected);
}

void ComQueue::onShareConfigRejected(uint8_t p0Share, uint8_t p1Share, uint8_t p2Share) {
  this->log_WARNING_LO_ShareConfigRejected(p0Share, p1Share, p2Share);
}

}  // namespace Components
