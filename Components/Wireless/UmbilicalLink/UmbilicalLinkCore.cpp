#include "UmbilicalLinkCore.hpp"

namespace PadLink {

bool UmbilicalLinkCore::computeReady(double now_s) const {
  if (!m_haveBit) return false;
  if (now_s - m_bitAt_s > m_p.bitMaxAge_s) return false;
  if ((m_bit & kRocketBitHardMask) != kRocketBitHardMask) return false;
  // 上級斷線互鎖：呼叫過 setUsInterlockGo 之後檢查結論；從未呼叫時只有 requireUsInterlock=true 才視為 NO-GO
  if (!m_haveUsGo) {
    if (m_p.requireUsInterlock) return false;
  } else if (!m_usGo) {
    return false;
  }
  if (m_haveUsGo && now_s - m_usGoAt_s > m_p.usGoMaxAge_s) return false;
  return m_mode == kModePadIdle || m_mode == kModeArmed;
}

bool UmbilicalLinkCore::tick(double now_s) {
  if (m_haveTx && (now_s - m_lastTx_s) < m_p.period_s) return false;
  m_haveTx = true;
  m_lastTx_s = now_s;

  RocketStatusMsg m;
  m.flightMode = m_mode;
  m.bitFlags = m_bit;
  m.ready = computeReady(now_s);
  const double mv = m_battV * 1000.0;
  m.battV_mV = (mv > 0.0) ? (mv > 65535.0 ? 65535u : static_cast<std::uint16_t>(mv + 0.5)) : 0u;
  m.bootCount = m_bootCount;

  std::uint8_t payload[kRocketStatusBytes];
  std::uint8_t frame[kMaxFrameBytes];
  const std::size_t plen = packRocketStatus(m, payload, sizeof(payload));
  const std::size_t flen =
      encodeFrame(PadMsgType::ROCKET_STATUS, m_seq++, payload, plen, frame, sizeof(frame));
  const int w = m_uart.write(frame, flen);
  if (w == static_cast<int>(flen)) {
    ++m_sent;
  } else {
    ++m_writeFail;  // 起飛後臍帶拔脫是預期的：只計數，不報錯
  }
  return true;
}

void UmbilicalLinkCore::onUmbilicalBytes(const std::uint8_t* data, std::size_t len,
                                         double now_s) {
  if (data == nullptr) return;
  DecodedFrame f;
  for (std::size_t i = 0; i < len; ++i) {
    if (!m_deframer.push(data[i], f)) continue;
    if (f.type != PadMsgType::PAD_TO_ROCKET) continue;  // 臍帶上箭只收架狀態
    PadToRocketMsg m;
    if (!unpackPadToRocket(f.payload, f.len, m)) continue;
    m_pad = m;
    m_havePad = true;
    m_lastPadRx_s = now_s;
    ++m_rx;
  }
}

}  // namespace PadLink
