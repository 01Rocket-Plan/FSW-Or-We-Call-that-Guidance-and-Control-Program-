#include "LinkDriverCore.hpp"

namespace Components {

bool linkParamsValid(const LinkParams& p) {
  return (p.txTimeout_s >= 0.0) && (p.initDeadline_s >= 0.0) &&
         (p.selftestDeadline_s >= 0.0) && (p.readyDeadline_s >= 0.0) &&
         (p.txTimeoutLimit > 0u);
}

LinkDriverCore::LinkDriverCore(ILinkBus& bus, ILinkSink& sink, ILinkTxQueue& txq)
    : m_bus(bus), m_sink(sink), m_txq(txq) {}

void LinkDriverCore::setState(DrvState s) {
  if (s == m_state) return;
  const DrvState from = m_state;
  m_state = s;
  m_sink.onStateChange(from, s);
}

void LinkDriverCore::start() {
  m_txInFlight = false;
  m_selftestTries = 0;
  m_consecTxTimeouts = 0;
  m_haveStart = false;
  setState(DrvState::INIT);
  m_sink.onComStatus(false);
  if (!linkParamsValid(m_params)) {
    enterFault(LinkEvent::FAULT, 5);
  }
}

void LinkDriverCore::enterFault(LinkEvent ev, uint32_t detail) {
  m_txInFlight = false;
  setState(DrvState::FAULT);
  m_sink.onEvent(ev, detail);
  m_sink.onEvent(LinkEvent::FAULT, detail);
  m_sink.onComStatus(false);
}

void LinkDriverCore::tick(double now_s) {
  if (!m_haveStart) {
    m_start_s = now_s;
    m_stateEnter_s = now_s;
    m_haveStart = true;
  }
  switch (m_state) {
    case DrvState::OFF:
      break;
    case DrvState::INIT:
      stepInit(now_s);
      break;
    case DrvState::SELFTEST:
      stepSelftest(now_s);
      break;
    case DrvState::READY:
      stepReady(now_s);
      break;
    case DrvState::FAULT:
      break;
    default:
      break;
  }
}

void LinkDriverCore::stepInit(double now_s) {
  if (now_s - m_stateEnter_s > m_params.initDeadline_s) {
    enterFault(LinkEvent::PHASE_TIMEOUT, 1);
    return;
  }
  if (!m_bus.init()) {
    enterFault(LinkEvent::FAULT, 1);
    return;
  }
  m_sink.onEvent(LinkEvent::INIT_OK, 0);
  m_stateEnter_s = now_s;
  setState(DrvState::SELFTEST);
}

void LinkDriverCore::stepSelftest(double now_s) {
  if (now_s - m_stateEnter_s > m_params.selftestDeadline_s) {
    m_sink.onEvent(LinkEvent::SELFTEST_FAIL, m_selftestTries);
    enterFault(LinkEvent::PHASE_TIMEOUT, 2);
    return;
  }
  if (m_bus.selftestLoopback()) {
    m_sink.onEvent(LinkEvent::SELFTEST_OK, 0);
    m_stateEnter_s = now_s;
    setState(DrvState::READY);
    m_sink.onEvent(LinkEvent::READY, 0);
    m_sink.onComStatus(true);
  } else {
    ++m_selftestTries;
    if (m_selftestTries >= 3) {
      m_sink.onEvent(LinkEvent::SELFTEST_FAIL, m_selftestTries);
      enterFault(LinkEvent::FAULT, 2);
    }
  }
}

void LinkDriverCore::stepReady(double now_s) {
  if (!m_bus.ready()) {
    if (now_s - m_stateEnter_s > m_params.readyDeadline_s) {
      enterFault(LinkEvent::PHASE_TIMEOUT, 3);
      return;
    }
    m_sink.onComStatus(false);
    return;
  }
  stepTx(now_s);
  stepRx();
}

void LinkDriverCore::stepTx(double now_s) {
  if (m_txInFlight) {
    const bool aborted = (m_txDone != nullptr) && m_txDone->takeTxAborted();
    const bool done = !aborted && ((m_txDone != nullptr) ? m_txDone->takeTxDone() : true);
    if (aborted) {
      // 傳輸層放棄這一幀（例：送一半斷線）：記丟幀，不算逾時；傳輸層已空出來
      m_txInFlight = false;
      ++m_txDroppedCount;
      m_sink.onEvent(LinkEvent::TX_FAIL, m_txInFlightLen);
      m_sink.onComStatus(true);
    } else if (done) {
      m_txInFlight = false;
      ++m_sentFrames;
      m_consecTxTimeouts = 0;
      m_sink.onComStatus(true);
    } else {
      if (now_s - m_txStart_s > m_params.txTimeout_s) {
        m_txInFlight = false;
        // 通知傳輸層放棄這一幀，否則需等清完才收新幀的傳輸層會卡死
        if (m_txDone != nullptr) m_txDone->abortTx();
        ++m_txTimeoutCount;
        ++m_txDroppedCount;
        ++m_consecTxTimeouts;
        m_sink.onEvent(LinkEvent::TX_TIMEOUT, m_txInFlightLen);
        m_sink.onComStatus(true);
        if (m_consecTxTimeouts >= m_params.txTimeoutLimit) {
          enterFault(LinkEvent::FAULT, 4);
        }
      }
      return;
    }
    // 傳輸層已空出來：同一 tick 就可以送下一包（往下走）
  }

  m_frameLen = m_txq.popFrame(m_frameBuf, sizeof(m_frameBuf));
  if (m_frameLen == 0) return;

  const int32_t sent = m_bus.writeFrame(m_frameBuf, m_frameLen);
  if (sent <= 0) {
    ++m_txDroppedCount;
    m_sink.onEvent(LinkEvent::TX_FAIL, m_frameLen);
    m_sink.onComStatus(true);
    return;
  }
  m_txInFlight = true;
  m_txInFlightLen = static_cast<uint32_t>(sent);
  m_txStart_s = now_s;
  m_sink.onComStatus(false);
}

void LinkDriverCore::stepRx() {
  uint8_t buf[kMaxFrameBytes];
  const int32_t n = m_bus.readBytes(buf, sizeof(buf));
  if (n > 0) m_sink.onUplink(buf, static_cast<uint32_t>(n));
}

}  // namespace Components
