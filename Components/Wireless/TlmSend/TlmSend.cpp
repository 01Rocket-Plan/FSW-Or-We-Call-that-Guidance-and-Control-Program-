// ======================================================================
// \title  TlmSend.cpp
// \brief  tlmSend F´ 外殼：run → TlmSendCore.tick → LogicalPacket → pktOut[層]。
// ======================================================================
#include "Components/Wireless/TlmSend/TlmSend.hpp"

#include "Components/Wireless/TlmSend/CorePackCodec.hpp"

namespace Components {

TlmSend::TlmSend(const char* compName)
    : TlmSendComponentBase(compName),
      m_core(),
      m_paramsLoaded(false),
      m_runCount(0),
      m_pktsSent(0),
      m_tlmDiv(0),
      m_defaultRateP1(0),
      m_defaultRateP2(0),
      m_defaultRateP3(100),
      m_defaultRateP4(200),
      m_defaultRateCore(20),
      m_defaultRateGps(100),
      m_lastGps{},
      m_haveGps(false),
      m_pktBuf{} {
  m_core.setTimeSource(this);
  m_core.setSink(this);
  m_core.setProvider(this);
  m_core.setEventSink(this);
  m_core.setSource(TlmSource::DS);
  // 預設速率＝FPP 預設（CorePack 5 Hz、GPS 1 Hz、P3 100、P4 200 拍 @ rg100Hz）；
  // P1／P2 佔位頻道預設停用（rateDiv=0＝停用，不佔頻寬）；parametersLoaded 會再套 prmDb 值
  (void)m_core.addChannel(kApidCorePack, 20);
  (void)m_core.addChannel(kApidGps, 100);
  (void)m_core.addChannel(kApidP1, 0);
  (void)m_core.addChannel(kApidP2, 0);
  (void)m_core.addChannel(kApidP3, 100);
  (void)m_core.addChannel(kApidP4, 200);
}

// F´ 開機逐個呼叫 parameterUpdated（其他參數還沒載完）→ 等 parametersLoaded 一次套
void TlmSend::parameterUpdated(FwPrmIdType) {
  if (m_paramsLoaded) {
    loadParams();
  }
}
void TlmSend::parametersLoaded() {
  m_paramsLoaded = true;
  loadParams();
}

void TlmSend::setSource(TlmSource src) { m_core.setSource(src); }

TlmSource TlmSend::source() const { return m_core.source(); }

void TlmSend::setDefaultRateDiv(U16 apid, U32 rateDiv) {
  switch (apid) {
    case kApidP1: m_defaultRateP1 = rateDiv; break;
    case kApidP2: m_defaultRateP2 = rateDiv; break;
    case kApidP3: m_defaultRateP3 = rateDiv; break;
    case kApidP4: m_defaultRateP4 = rateDiv; break;
    case kApidCorePack: m_defaultRateCore = rateDiv; break;
    case kApidGps: m_defaultRateGps = rateDiv; break;
    default: break;
  }
  (void)m_core.setRateDiv(apid, rateDiv);
}

void TlmSend::loadParams() {
  Fw::ParamValid v;
  const U32 p1 = this->paramGet_APID_RATE_DIV_P1(v);
  (void)m_core.setRateDiv(kApidP1, (v == Fw::ParamValid::VALID) ? p1 : m_defaultRateP1);
  const U32 p2 = this->paramGet_APID_RATE_DIV_P2(v);
  (void)m_core.setRateDiv(kApidP2, (v == Fw::ParamValid::VALID) ? p2 : m_defaultRateP2);
  const U32 p3 = this->paramGet_APID_RATE_DIV_P3(v);
  (void)m_core.setRateDiv(kApidP3, (v == Fw::ParamValid::VALID) ? p3 : m_defaultRateP3);
  const U32 p4 = this->paramGet_APID_RATE_DIV_P4(v);
  (void)m_core.setRateDiv(kApidP4, (v == Fw::ParamValid::VALID) ? p4 : m_defaultRateP4);
  const U32 core = this->paramGet_APID_RATE_DIV_CORE(v);
  (void)m_core.setRateDiv(kApidCorePack, (v == Fw::ParamValid::VALID) ? core : m_defaultRateCore);
  const U32 gps = this->paramGet_APID_RATE_DIV_GPS(v);
  (void)m_core.setRateDiv(kApidGps, (v == Fw::ParamValid::VALID) ? gps : m_defaultRateGps);
}

void TlmSend::gnssIn_handler(FwIndexType, const RocketTypes::GnssFix& fix) {
  m_lastGps = GpsPack::fromRadAndMeters(fix.get_lat_rad(), fix.get_lon_rad(), fix.get_altMsl_m(),
                                        static_cast<uint8_t>(fix.get_fixType()), fix.get_numSats(), fix.get_hdop());
  m_haveGps = true;
}

void TlmSend::run_handler(FwIndexType, U32) {
  ++m_runCount;
  m_core.tick();
  if (++m_tlmDiv >= kTlmEveryTicks) {
    m_tlmDiv = 0;
    this->tlmWrite_PktsSent(m_pktsSent);
    this->tlmWrite_TimeNonMonoCount(m_core.timeNonMonoCount());
  }
}

void TlmSend::SET_ENABLED_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U16 apid, U8 enabled) {
  const bool ok = m_core.setEnabled(apid, enabled != 0);
  this->cmdResponse_out(opCode, cmdSeq, ok ? Fw::CmdResponse::OK : Fw::CmdResponse::VALIDATION_ERROR);
}

double TlmSend::now_s() {
  const Fw::Time now = this->getTime();
  return static_cast<double>(now.getSeconds()) + static_cast<double>(now.getUSeconds()) * 1e-6;
}

FwIndexType TlmSend::portForApid(U16 apid) {
  switch (apid) {
    case kApidCorePack:
      return 0;  // P1
    case kApidGps:
      return kGpsPktOutPort;  // 暫時 P1（見 kGpsPktOutPort 註解）
    case kApidP1:
      return 0;
    case kApidP2:
      return 1;
    case kApidP3:
      return 2;
    default:
      return 3;  // P4（含未分類）
  }
}

uint16_t TlmSend::sample(uint16_t apid, uint8_t* buf, uint16_t cap) {
  // TODO(無線組)：tlmIn 埠（各元件頻道，合約 §9）還沒有；接上前 CorePack／GPS 先用固定測試值
  // （欄位全 0、旗標 0）填滿版面，讓空中幀大小真實。真值等拓樸核准後接。
  if (apid == kApidCorePack) {
    CorePack::Pack p{};
    // 欄位全 0、旗標 0（佔位；w 分量 0 不是合法四元數，但這是佔位）
    return static_cast<uint16_t>(CorePack::encode(p, buf, cap));
  }
  if (apid == kApidGps) {
    const GpsPack::Pack p = m_haveGps ? m_lastGps : GpsPack::Pack{};
    return static_cast<uint16_t>(GpsPack::encode(p, buf, cap));
  }
  // 其他頻道（P1..P4 佔位）：4 B 佔位酬載＝tlmSend run 計數（大端）
  if (buf == nullptr || cap < 4) return 0;
  buf[0] = static_cast<uint8_t>(m_runCount >> 24);
  buf[1] = static_cast<uint8_t>(m_runCount >> 16);
  buf[2] = static_cast<uint8_t>(m_runCount >> 8);
  buf[3] = static_cast<uint8_t>(m_runCount);
  return 4;
}

void TlmSend::onPacket(const TlmPacket& p) {
  const FwIndexType port = portForApid(p.apid);
  if (!this->isConnected_pktOut_OutputPort(port)) return;
  WirelessPkt::Header h;
  h.type = static_cast<uint8_t>(p.type);
  h.source = static_cast<uint8_t>(p.src);
  h.apid = p.apid;
  h.seq = p.hdr.seq;
  h.bootCount = p.bootCount;
  h.t_s = p.hdr.t_s;
  h.valid = p.hdr.valid;
  const size_t n = WirelessPkt::encode(h, p.payload, p.payloadLen, m_pktBuf, sizeof(m_pktBuf));
  if (n == 0) return;
  Fw::Buffer b(m_pktBuf, static_cast<Fw::Buffer::SizeType>(n));
  ComCfg::FrameContext ctx;
  ctx.set_comQueueIndex(port + 1);  // 優先層號（P1..P4）
  this->pktOut_out(port, b, ctx);
  ++m_pktsSent;
}

void TlmSend::onTimeNonMonotonic(uint16_t apid, double prev_s, double cur_s) {
  this->log_WARNING_LO_TimeNonMonotonic(apid, prev_s, cur_s);
}

}  // namespace Components
