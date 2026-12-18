#include "RfDriverCore.hpp"

namespace Components {

LoraModemConfig loraConfigFromRfParams(const RfParams& p) {
  LoraModemConfig c{};
  c.sf = p.spreadingFactor;
  c.bw_Hz = loraBwHz(p.bandwidth);  // 無效編碼 → 0 → loraConfigValid 為 false
  c.cr = static_cast<uint8_t>(p.codingRate);
  c.preambleLen = p.preambleLen;
  c.explicitHeader = !p.implicitHeader;
  c.crcOn = p.crcOn;
  c.ldro = p.lowDataRateOptimize;
  return c;
}

bool rfParamsValid(const RfParams& p) {
  return (p.tickPeriod_us > 0u) && loraConfigValid(loraConfigFromRfParams(p));
}

RfDriverCore::RfDriverCore(IRfBus& bus, IRfSink& sink, IRfTxQueue& txq)
    : m_bus(bus), m_sink(sink), m_txq(txq) {}

void RfDriverCore::setState(DrvState s) {
  if (s == m_state) return;
  const DrvState from = m_state;
  m_state = s;
  m_sink.onStateChange(from, s);
}

void RfDriverCore::start() {
  m_txInFlight = false;
  m_txTicksElapsed = 0;
  m_selftestTries = 0;
  m_consecTxTimeouts = 0;
  m_haveStart = false;
  // 空中時間預算：清空環形桶與超標狀態（重新開機重新統計）
  for (uint32_t i = 0; i < kBudgetBuckets; ++i) m_budgetBuckets[i] = 0;
  m_budgetHead = 0;
  m_budgetTickInBucket = 0;
  m_budgetOver = false;
  m_budgetOverCount = 0;
  setState(DrvState::INIT);
  m_sink.onComStatus(false);
  if (!rfParamsValid(m_params)) {
    // LoRa 參數組合不合法（例：SF6＋顯式標頭、SF 超出 6..12）：不能算空中時間，也不該讓硬體這樣設
    enterFault(RfEvent::FAULT, 5);
  }
}

void RfDriverCore::enterFault(RfEvent ev, uint32_t detail) {
  m_txInFlight = false;
  setState(DrvState::FAULT);
  m_sink.onEvent(ev, detail);
  m_sink.onEvent(RfEvent::FAULT, detail);
  m_sink.onComStatus(false);
}

void RfDriverCore::tick(double now_s) {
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

void RfDriverCore::stepInit(double now_s) {
  if (now_s - m_stateEnter_s > m_params.initDeadline_s) {
    enterFault(RfEvent::PHASE_TIMEOUT, 1);
    return;
  }
  if (!m_bus.init()) {
    enterFault(RfEvent::FAULT, 1);
    return;
  }
  m_sink.onEvent(RfEvent::INIT_OK, 0);
  m_stateEnter_s = now_s;
  setState(DrvState::SELFTEST);
}

void RfDriverCore::stepSelftest(double now_s) {
  if (now_s - m_stateEnter_s > m_params.selftestDeadline_s) {
    m_sink.onEvent(RfEvent::SELFTEST_FAIL, m_selftestTries);
    enterFault(RfEvent::PHASE_TIMEOUT, 2);
    return;
  }
  if (m_bus.selftestLoopback()) {
    m_sink.onEvent(RfEvent::SELFTEST_OK, 0);
    m_stateEnter_s = now_s;
    setState(DrvState::READY);
    m_sink.onEvent(RfEvent::READY, 0);
    m_sink.onComStatus(true);
  } else {
    ++m_selftestTries;
    if (m_selftestTries >= 3) {
      m_sink.onEvent(RfEvent::SELFTEST_FAIL, m_selftestTries);
      enterFault(RfEvent::FAULT, 2);
    }
  }
}

void RfDriverCore::stepReady(double now_s) {
  // 空中時間模型：每個 tick 都算（無論 bus.ready()），因為無線電照樣在發
  if (m_txInFlight && m_txTicksElapsed < 0xFFFFFFFFu) ++m_txTicksElapsed;
  // 預算視窗：每個 tick 前進一格（與是否在送無關，時間照樣流動）
  if (m_params.budgetWindow_ticks > 0u) {
    const uint32_t bt = bucketTicks();
    if (++m_budgetTickInBucket >= bt) {
      m_budgetTickInBucket = 0;
      m_budgetHead = (m_budgetHead + 1u) % kBudgetBuckets;
      m_budgetBuckets[m_budgetHead] = 0;  // 清掉最舊的桶
    }
  }
  // overall ready-phase deadline only applies until first successful link ready;
  // once READY, use for optional re-init — here we just require bus.ready().
  if (!m_bus.ready()) {
    if (now_s - m_stateEnter_s > m_params.readyDeadline_s) {
      enterFault(RfEvent::PHASE_TIMEOUT, 3);
      return;
    }
    m_sink.onComStatus(false);
    return;
  }
  stepTx(now_s);
  stepRx();
}

void RfDriverCore::stepTx(double now_s) {
  if (m_txInFlight) {
    const bool aborted = (m_txDone != nullptr) && m_txDone->takeTxAborted();
    // 完成條件：有 TxDone 來源就等它；沒有就照空中時間數 tick（ceil(ToA / tickPeriod_us)）
    const bool done = !aborted && ((m_txDone != nullptr) ? m_txDone->takeTxDone()
                                                         : (m_txTicksElapsed >= m_txAirtimeTicks));
    if (aborted) {
      // 傳輸層放棄這一幀（例：BLE 送一半斷線）：記丟幀，不算逾時；傳輸層已空出來
      m_txInFlight = false;
      ++m_txDroppedCount;
      m_sink.onEvent(RfEvent::TX_FAIL, m_txInFlightLen);
      m_sink.onComStatus(true);
    } else if (done) {
      m_txInFlight = false;
      ++m_sentFrames;
      m_consecTxTimeouts = 0;
      // 空中時間預算：這一幀送完，把空中時間記進視窗（非 LoRa 不計入）
      const bool lora = (m_txDone == nullptr) || m_txDone->usesLoraAirtime();
      if (lora) recordAirtime(m_txAirtime_us);
      m_sink.onComStatus(true);
    } else {
      // 逾時：超過「預期送完時間（LoRa 空中時間；非 LoRa 為 0）+ txTimeout_s」還沒完成
      const double limit_s = static_cast<double>(m_txAirtime_us) * 1.0e-6 + m_params.txTimeout_s;
      if (now_s - m_txStart_s > limit_s) {
        m_txInFlight = false;
        // 通知傳輸層放棄這一幀：否則像 BLE 這種「上一幀沒清掉就不收新幀」的傳輸層會一直卡住，
        // 下一幀出不了佇列、也就不會再逾時，連續 txTimeoutLimit 次到不了 FAULT
        if (m_txDone != nullptr) m_txDone->abortTx();
        ++m_txTimeoutCount;
        ++m_txDroppedCount;
        ++m_consecTxTimeouts;
        m_sink.onEvent(RfEvent::TX_TIMEOUT, m_txInFlightLen);
        m_sink.onComStatus(true);
        if (m_consecTxTimeouts >= m_params.txTimeoutLimit) {
          enterFault(RfEvent::FAULT, 4);
        }
      }
      return;
    }
    // 傳輸層已空出來：同一 tick 就可以送下一包（往下走）
  }

  m_frameLen = m_txq.popFrame(m_frameBuf, sizeof(m_frameBuf));
  if (m_frameLen == 0) return;

  const bool lora = (m_txDone == nullptr) || m_txDone->usesLoraAirtime();
  const LoraModemConfig modem = loraConfigFromRfParams(m_params);
  if (lora && loraTimeOnAirUs(modem, m_frameLen) == 0u) {
    // SX1278 單包 PL 只能 1..255（RegPayloadLength 8 bit）：發不出去，不交給硬體
    ++m_txDroppedCount;
    m_sink.onEvent(RfEvent::TX_FAIL, m_frameLen);
    m_sink.onComStatus(true);
    return;
  }

  const int32_t sent = m_bus.writeFrame(m_frameBuf, m_frameLen);
  if (sent <= 0) {
    ++m_txDroppedCount;
    m_sink.onEvent(RfEvent::TX_FAIL, m_frameLen);
    m_sink.onComStatus(true);
    return;
  }
  m_txInFlight = true;
  m_txInFlightLen = static_cast<uint32_t>(sent);
  m_txStart_s = now_s;
  // 非 LoRa 傳輸層（BLE）：預期送完時間 0，逾時＝送出後 txTimeout_s
  m_txAirtime_us = lora ? loraTimeOnAirUs(modem, m_txInFlightLen) : 0u;
  m_txAirtimeTicks = lora ? loraAirtimeTicks(modem, m_txInFlightLen, m_params.tickPeriod_us) : 0u;
  m_txTicksElapsed = 0;
  m_sink.onComStatus(false);
}

void RfDriverCore::stepRx() {
  // 對齊 m_frameBuf（512 B），讓 WiFi 等載體 256..512 B 上行資料報不被截斷；LoRa 幀仍 ≤255 B
  uint8_t buf[512];
  const int32_t n = m_bus.readBytes(buf, sizeof(buf));
  if (n > 0) m_sink.onUplink(buf, static_cast<uint32_t>(n));
}

// ---- 空中時間預算（issue #64 §2.5）----

uint32_t RfDriverCore::bucketTicks() const {
  // 把 budgetWindow_ticks 切成 kBudgetBuckets 桶；至少 1 tick／桶
  if (m_params.budgetWindow_ticks == 0u) return 1u;
  uint32_t bt = m_params.budgetWindow_ticks / kBudgetBuckets;
  if (bt == 0u) bt = 1u;
  return bt;
}

uint64_t RfDriverCore::windowAirtimeUs() const {
  uint64_t sum = 0;
  for (uint32_t i = 0; i < kBudgetBuckets; ++i) sum += m_budgetBuckets[i];
  return sum;
}

uint32_t RfDriverCore::dutyPermille() const {
  if (m_params.budgetWindow_ticks == 0u || m_params.tickPeriod_us == 0u) return 0u;
  // 視窗長度 µs＝「實際桶化後的視窗」＝每桶 tick 數 × 桶數 × tickPeriod_us
  // （Review #64：不能直接用 budgetWindow_ticks；<100 拍或不是 100 的倍數時實際視窗不同，佔用率會算錯）
  const uint64_t window_us = static_cast<uint64_t>(bucketTicks()) * static_cast<uint64_t>(kBudgetBuckets) *
                             static_cast<uint64_t>(m_params.tickPeriod_us);
  if (window_us == 0u) return 0u;
  const uint64_t air = windowAirtimeUs();
  // 千分比：air / window × 1000（整數，四捨五入到最近）
  const uint64_t num = air * 1000u;
  uint64_t permille = num / window_us;
  if ((num % window_us) * 2u >= window_us) ++permille;
  if (permille > 1000u) permille = 1000u;
  return static_cast<uint32_t>(permille);
}

void RfDriverCore::recordAirtime(uint64_t airtime_us) {
  if (m_params.budgetWindow_ticks == 0u) return;
  // 記進目前桶
  m_budgetBuckets[m_budgetHead] += airtime_us;
  // 檢查是否超標（maxDutyPermille==0 表示關閉檢查）
  if (m_params.maxDutyPermille == 0u) return;
  const uint32_t permille = dutyPermille();
  if (permille > static_cast<uint32_t>(m_params.maxDutyPermille)) {
    if (!m_budgetOver) {
      // 進入超標狀態：只計數＋發一次事件，不丟幀、不限速
      m_budgetOver = true;
      ++m_budgetOverCount;
      m_sink.onEvent(RfEvent::BUDGET_OVER, permille);
    }
  } else {
    // 回到門檻以下：重新武裝
    m_budgetOver = false;
  }
}

}  // namespace Components
