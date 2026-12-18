#include "Components/Wireless/UplinkAuth/UplinkPipelineCore.hpp"

namespace UplinkAuth {

namespace {
struct ForwardFlag {
  bool called = false;
};

void markForwarded(void* ctx) {
  if (ctx != nullptr) {
    static_cast<ForwardFlag*>(ctx)->called = true;
  }
}

PipelineStatus mapAuthError(AuthStatus st) {
  switch (st) {
    case AuthStatus::Replay:
      return PipelineStatus::REPLAY;
    case AuthStatus::AuthFail:
      return PipelineStatus::AUTH_FAIL;
    case AuthStatus::MissingKey:
      return PipelineStatus::MISSING_KEY;
    case AuthStatus::StoreFail:
      return PipelineStatus::STORE_FAIL;
    case AuthStatus::CounterInvalid:
      return PipelineStatus::COUNTER_INVALID;
    case AuthStatus::BadInput:
    default:
      return PipelineStatus::MALFORMED_CMD;
  }
}
}  // namespace

UplinkPipelineCore::UplinkPipelineCore(UplinkAuthCore& auth, IUplinkPolicy& policy,
                                       IUplinkSink& sink)
    : m_auth(auth), m_policy(policy), m_sink(sink) {}

PipelineStatus UplinkPipelineCore::processFrame(const std::uint8_t* rawFrame,
                                                std::size_t rawLen, double t_s,
                                                std::uint8_t bootCount) {
  Components::ParsedFrame pf{};
  const Components::DeframeStatus ds = Components::FramerCore::parse(rawFrame, rawLen, pf);
  if (ds != Components::DeframeStatus::OK) {
    ++m_deframeErrorCount;
    ++m_rejectedCount;
    m_sink.onDeframeError(ds, rawLen);
    return PipelineStatus::DEFRAME_ERROR;
  }

  if (pf.type != Components::FrameType::CMD || pf.source != Components::FrameSource::GROUND) {
    ++m_rejectedCount;
    m_sink.onRejected(PipelineStatus::UNEXPECTED_FRAME, 0u, pf.seq);
    return PipelineStatus::UNEXPECTED_FRAME;
  }

  Codec::DecodedCmd cmd{};
  if (!Codec::decodeCmd(pf.payload, pf.payloadLen, cmd) || cmd.cmdCounter != pf.seq) {
    ++m_rejectedCount;
    m_sink.onRejected(PipelineStatus::MALFORMED_CMD, cmd.opcode, pf.seq);
    return PipelineStatus::MALFORMED_CMD;
  }

  if (cmd.vehicleId != m_vehicleId) {
    ++m_rejectedCount;
    m_sink.onRejected(PipelineStatus::VEHICLE_MISMATCH, cmd.opcode, cmd.cmdCounter);
    return PipelineStatus::VEHICLE_MISMATCH;
  }

  ForwardFlag fwd{};
  const AuthStatus authSt = m_auth.accept(
      cmd.cmdCounter, cmd.opcode, cmd.vehicleId, cmd.args, cmd.argLen,
      cmd.authTag, cmd.tagLen, &markForwarded, &fwd);
  if (authSt != AuthStatus::Ok || !fwd.called) {
    const PipelineStatus ps = mapAuthError(authSt);
    ++m_rejectedCount;
    if (ps == PipelineStatus::REPLAY) {
      ++m_replayCount;
    } else if (ps == PipelineStatus::AUTH_FAIL) {
      ++m_authFailCount;
    }
    m_sink.onRejected(ps, cmd.opcode, cmd.cmdCounter);
    return ps;
  }

  const bool authVerified = m_auth.hmacExemptTable().requiresHmac(cmd.opcode);
  if (!m_policy.allowCommand(cmd.opcode, cmd.vehicleId, cmd.args, cmd.argLen, authVerified)) {
    ++m_rejectedCount;
    m_sink.onRejected(PipelineStatus::WHITELIST_DENIED, cmd.opcode, cmd.cmdCounter);
    return PipelineStatus::WHITELIST_DENIED;
  }

  ++m_acceptedCount;
  if (cmd.opcode == OpcodeAuthTable::kProvisionalAbortOpcode) {
    const bool firstExec = !m_abortLatched;
    if (firstExec) {
      m_abortLatched = true;
      ++m_abortExecCount;
    } else {
      ++m_abortRetryCount;
    }
    m_sink.onAbort(cmd.cmdCounter, firstExec);
    const Codec::AckStatus ackSt =
        firstExec ? Codec::AckStatus::OK : Codec::AckStatus::OK_ALREADY_ABORTED;
    emitAck(cmd.cmdCounter, cmd.opcode, ackSt, t_s, bootCount);
  } else {
    m_sink.onCommand(cmd);
    emitAck(cmd.cmdCounter, cmd.opcode, Codec::AckStatus::OK, t_s, bootCount);
  }
  return PipelineStatus::OK;
}

void UplinkPipelineCore::emitAck(std::uint32_t ackedSeq, std::uint16_t opcode,
                                 Codec::AckStatus status, double t_s,
                                 std::uint8_t bootCount) {
  Codec::AckPayload ack{};
  ack.ackedSeq = ackedSeq;
  ack.opcode = opcode;
  ack.status = status;
  ack.flags = m_abortLatched ? Codec::kAckFlagAbortLatched : 0u;
  ack.vehicleId = m_vehicleId;

  std::uint8_t payloadBuf[Codec::kAckPayloadBytes];
  const std::size_t payloadLen = Codec::encodeAck(ack, payloadBuf, sizeof(payloadBuf));
  if (payloadLen == 0) return;

  Components::WirelessPkt::Header h{};
  h.type = static_cast<std::uint8_t>(Components::FrameType::ACK);
  h.source = m_vehicleId;
  h.apid = m_ackApid;
  h.seq = ++m_ackSeq;
  h.bootCount = bootCount;
  h.t_s = t_s;
  h.valid = true;

  std::uint8_t logicalBuf[Components::WirelessPkt::kHeaderBytes + Codec::kAckPayloadBytes];
  const std::size_t logicalLen = Components::WirelessPkt::encode(
      h, payloadBuf, payloadLen, logicalBuf, sizeof(logicalBuf));
  if (logicalLen == 0) return;

  ++m_ackSentCount;
  m_sink.onEmitAck(logicalBuf, logicalLen);
}

}  // namespace UplinkAuth
