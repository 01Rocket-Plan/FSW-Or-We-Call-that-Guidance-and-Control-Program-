// ======================================================================
// \title  UplinkAuth.cpp
// \brief  UplinkAuth F´ 外殼：linkDriver.dataOut → 解幀 → HMAC/防重放 → 白名單 → ACK → comQueue。
// ======================================================================
#include "Components/Wireless/UplinkAuth/UplinkAuth.hpp"

#include <cstring>

namespace Components {

UplinkAuth::UplinkAuth(const char* compName, ::UplinkAuth::IAuthNvStore& store)
    : UplinkAuthComponentBase(compName),
      m_auth(store),
      m_whitelistTable(),
      m_whitelistGate(m_whitelistTable, *this, *this),
      m_pipeline(m_auth, *this, *this),
      m_currentMode(RocketTypes::FlightModeId::PAD_IDLE),
      m_paramsLoaded(false),
      m_bootCount(0),
      m_ackBuf{} {}

void UplinkAuth::configure() {
  (void)m_auth.init();
  if (!m_auth.pskLoaded()) {
    this->log_WARNING_HI_MissingPsk();
  }
  publishTelemetry();
}

void UplinkAuth::parameterUpdated(FwPrmIdType) {
  if (m_paramsLoaded) {
    loadParams();
  }
}

void UplinkAuth::parametersLoaded() {
  m_paramsLoaded = true;
  loadParams();
}

void UplinkAuth::loadParams() {
  Fw::ParamValid v;
  const U8 vid = this->paramGet_vehicleId(v);
  if (vid == static_cast<U8>(FrameSource::DS) || vid == static_cast<U8>(FrameSource::US)) {
    m_pipeline.setVehicleId(vid);
  }
  const U16 apid = this->paramGet_ackApid(v);
  if ((apid & 0xF800u) == 0u) {
    m_pipeline.setAckApid(apid);
  }
}

double UplinkAuth::nowSeconds() {
  const Fw::Time t = this->getTime();
  return static_cast<double>(t.getSeconds()) +
         static_cast<double>(t.getUSeconds()) * 1e-6;
}

void UplinkAuth::modeIn_handler(FwIndexType, const RocketTypes::FlightModeId& mode) {
  m_currentMode = mode;
}

void UplinkAuth::dataIn_handler(FwIndexType, Fw::Buffer& data, const ComCfg::FrameContext&) {
  const double t_s = nowSeconds();
  (void)m_pipeline.processFrame(data.getData(), static_cast<std::size_t>(data.getSize()),
                                t_s, m_bootCount);
  publishTelemetry();
}

bool UplinkAuth::allowCommand(std::uint16_t opcode, std::uint8_t vehicleId,
                              const std::uint8_t* args, std::uint16_t argLen,
                              bool authVerified) {
  ::UplinkAuth::Whitelist::CmdView view{};
  view.opcode = opcode;
  view.mode = m_currentMode;
  view.vehicle = (vehicleId == static_cast<std::uint8_t>(FrameSource::US))
                     ? ::UplinkAuth::Whitelist::VehicleRole::US
                     : ::UplinkAuth::Whitelist::VehicleRole::DS;
  view.args = args;
  view.argLen = argLen;
  view.authVerified = authVerified;
  const ::UplinkAuth::Whitelist::GateDecision dec = m_whitelistGate.handle(view);
  return dec == ::UplinkAuth::Whitelist::GateDecision::ALLOW;
}

void UplinkAuth::onAbort(std::uint32_t cmdCounter, bool firstExecution) {
  this->log_WARNING_HI_AbortAccepted(cmdCounter, !firstExecution);
}

void UplinkAuth::onCommand(const ::UplinkAuth::Codec::DecodedCmd& cmd) {
  this->log_ACTIVITY_HI_CmdAccepted(cmd.cmdCounter, cmd.opcode);
}

void UplinkAuth::onEmitAck(const std::uint8_t* logicalPkt, std::size_t len) {
  if (logicalPkt == nullptr || len == 0 || len > sizeof(m_ackBuf)) {
    return;
  }
  std::memcpy(m_ackBuf, logicalPkt, len);
  if (this->isConnected_ackOut_OutputPort(0)) {
    Fw::Buffer b(m_ackBuf, static_cast<Fw::Buffer::SizeType>(len));
    ComCfg::FrameContext ctx;
    this->ackOut_out(0, b, ctx);
  }
}

void UplinkAuth::onDeframeError(DeframeStatus status, std::size_t rawLen) {
  this->log_WARNING_LO_DeframeError(static_cast<U8>(status), static_cast<U32>(rawLen));
}

void UplinkAuth::onRejected(::UplinkAuth::PipelineStatus status, std::uint16_t opcode,
                            std::uint32_t cmdCounter) {
  this->log_WARNING_LO_CmdRejected(static_cast<U8>(status), opcode, cmdCounter);
}

void UplinkAuth::onCommand(const ::UplinkAuth::Whitelist::CmdView&) {
  // WhitelistGate 核准後由 UplinkPipelineCore 統一分派 onAbort／onCommand 並發 ACK
}

void UplinkAuth::onCmdRejected(const ::UplinkAuth::Whitelist::CmdView&,
                               ::UplinkAuth::Whitelist::DenyReason) {
  // 由 UplinkPipelineCore::onRejected 統一發 CmdRejected 事件
}

void UplinkAuth::publishTelemetry() {
  this->tlmWrite_AcceptedCount(m_pipeline.acceptedCount());
  this->tlmWrite_RejectedCount(m_pipeline.rejectedCount());
  this->tlmWrite_ReplayCount(m_pipeline.replayCount());
  this->tlmWrite_AuthFailCount(m_pipeline.authFailCount());
  this->tlmWrite_DeframeErrorCount(m_pipeline.deframeErrorCount());
  this->tlmWrite_AckSentCount(m_pipeline.ackSentCount());
  this->tlmWrite_AbortLatched(m_pipeline.abortLatched());
  this->tlmWrite_LastCmdCounter(m_auth.lastCmdCounter());
}

}  // namespace Components
