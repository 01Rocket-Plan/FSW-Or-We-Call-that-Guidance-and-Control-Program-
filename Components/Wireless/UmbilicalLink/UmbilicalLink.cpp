// ======================================================================
// \title  UmbilicalLink.cpp
// \brief  箭體 ↔ 發射架 臍帶鏈路 F´ 外殼：schedIn → Core.tick → uartOut／padStatusOut／遙測。
// ======================================================================
#include "Components/Wireless/UmbilicalLink/UmbilicalLink.hpp"

#include <cstring>

#include "Fw/Logger/Logger.hpp"

namespace Components {

namespace {

PadState toFppPadState(std::uint8_t raw) {
  if (raw <= static_cast<std::uint8_t>(PadState::NO_LIFTOFF)) {
    return static_cast<PadState::T>(raw);
  }
  return PadState::SAFE;
}

}  // namespace

UmbilicalLink::UmbilicalLink(const char* compName, std::uint8_t bootCount)
    : UmbilicalLinkComponentBase(compName),
      m_core(*this, bootCount),
      m_paramsLoaded(false),
      m_txBuf{} {}

F64 UmbilicalLink::nowSeconds() {
  if (!this->isConnected_timeCaller_OutputPort(0)) {
    return 0.0;
  }
  const Fw::Time now = this->getTime();
  return static_cast<F64>(now.getSeconds()) + static_cast<F64>(now.getUSeconds()) * 1e-6;
}

void UmbilicalLink::parameterUpdated(FwPrmIdType) {
  if (m_paramsLoaded) {
    loadParams();
  }
}

void UmbilicalLink::parametersLoaded() {
  m_paramsLoaded = true;
  loadParams();
  const F64 now_s = nowSeconds();
  Fw::ParamValid v;
  const F64 period_s = this->paramGet_period_s(v);
  const F64 bitMaxAge_s = this->paramGet_bitMaxAge_s(v);
  const F64 padLinkTimeout_s = this->paramGet_padLinkTimeout_s(v);
  Fw::Logger::log(
      "UmbilicalLink initialized period_s=%.3f bitMaxAge_s=%.3f padLinkTimeout_s=%.3f ready=%u padLinkOk=%u\n",
      period_s, bitMaxAge_s, padLinkTimeout_s,
      static_cast<unsigned>(m_core.computeReady(now_s) ? 1u : 0u),
      static_cast<unsigned>(m_core.padLinkOk(now_s) ? 1u : 0u));
}

void UmbilicalLink::loadParams() {
  Fw::ParamValid v;
  PadLink::UmbilicalLinkParams p;
  const F64 period_s = this->paramGet_period_s(v);
  const F64 bitMaxAge_s = this->paramGet_bitMaxAge_s(v);
  const F64 padLinkTimeout_s = this->paramGet_padLinkTimeout_s(v);
  if (period_s > 0.0) {
    p.period_s = period_s;
  }
  if (bitMaxAge_s > 0.0) {
    p.bitMaxAge_s = bitMaxAge_s;
  }
  if (padLinkTimeout_s > 0.0) {
    p.padLinkTimeout_s = padLinkTimeout_s;
  }
  const F64 usGoMaxAge_s = this->paramGet_usGoMaxAge_s(v);
  if (usGoMaxAge_s > 0.0) {
    p.usGoMaxAge_s = usGoMaxAge_s;
  }
  m_core.configure(p);
}

int UmbilicalLink::write(const std::uint8_t* data, std::size_t len) {
  if (data == nullptr || len == 0 || len > sizeof(m_txBuf)) {
    return 0;
  }
  if (!this->isConnected_uartOut_OutputPort(0)) {
    return 0;  // 未接 UART 或離架拔脫皆屬預期：回 0 讓 Core 計入 WriteFailures，不報錯
  }
  std::memcpy(m_txBuf, data, len);
  Fw::Buffer buf(m_txBuf, static_cast<Fw::Buffer::SizeType>(len));
  this->uartOut_out(0, buf);
  return static_cast<int>(len);
}

void UmbilicalLink::schedIn_handler(FwIndexType, U32) {
  const F64 now_s = nowSeconds();
  if (m_core.tick(now_s)) {
    publishOutputs(now_s);
  }
}

void UmbilicalLink::modeIn_handler(FwIndexType, const RocketTypes::FlightModeId& mode) {
  m_core.setMode(static_cast<std::uint8_t>(mode.e));
}

void UmbilicalLink::bitIn_handler(FwIndexType, U16 bitFlags, F32 battV_V) {
  m_core.setBit(bitFlags, nowSeconds());
  m_core.setBattV(static_cast<double>(battV_V));
}

void UmbilicalLink::usGoIn_handler(FwIndexType, bool go) {
  m_core.setUsInterlockGo(go, nowSeconds());
}

void UmbilicalLink::uartIn_handler(FwIndexType, Fw::Buffer& fwBuffer) {
  m_core.onUmbilicalBytes(fwBuffer.getData(), static_cast<std::size_t>(fwBuffer.getSize()), nowSeconds());
}

void UmbilicalLink::publishOutputs(F64 now_s) {
  const bool linkOk = m_core.padLinkOk(now_s);
  const PadLink::PadToRocketMsg& pad = m_core.lastPadStatus();
  const PadState fppState = toFppPadState(pad.padState);

  if (this->isConnected_padStatusOut_OutputPort(0)) {
    const F32 countdown_s = static_cast<F32>(pad.countdown_ds) * 0.1f;
    this->padStatusOut_out(0, fppState, countdown_s, pad.flags, linkOk);
  }

  this->tlmWrite_SentFrames(m_core.sentFrames());
  this->tlmWrite_WriteFailures(m_core.writeFailures());
  this->tlmWrite_Ready(m_core.computeReady(now_s));
  this->tlmWrite_PadLinkOk(linkOk);
  this->tlmWrite_PadState(fppState);
  this->tlmWrite_RxFrames(m_core.rxFrames());
  this->tlmWrite_RxCrcErrors(m_core.rxCrcErrors());
}

}  // namespace Components
