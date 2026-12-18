// UplinkPipelineCore：空中幀解幀 → HMAC/防重放 → 白名單 → 冪等中止 → ACK 邏輯封包
// 純 C++14、零動態配置、不依賴 F´；同時供 host 測試與 Components::UplinkAuth 使用。
#ifndef UPLINKAUTH_UPLINKPIPELINECORE_HPP
#define UPLINKAUTH_UPLINKPIPELINECORE_HPP

#include "Components/Wireless/Framer/FramerCore.hpp"
#include "Components/Wireless/Ports/LogicalPacket.hpp"
#include "Components/Wireless/UplinkAuth/UplinkAuthCore.hpp"
#include "Components/Wireless/UplinkAuth/UplinkPacketCodec.hpp"

#include <cstddef>
#include <cstdint>

namespace UplinkAuth {

enum class PipelineStatus : std::uint8_t {
  OK = 0,
  DEFRAME_ERROR = 1,
  UNEXPECTED_FRAME = 2,
  MALFORMED_CMD = 3,
  VEHICLE_MISMATCH = 4,
  AUTH_FAIL = 5,
  REPLAY = 6,
  MISSING_KEY = 7,
  STORE_FAIL = 8,
  COUNTER_INVALID = 9,
  WHITELIST_DENIED = 10,
};

//! 白名單檢查介面（由 F´ 層接 WhitelistGate，或 host 測試注入假政策）
class IUplinkPolicy {
 public:
  virtual ~IUplinkPolicy() = default;
  virtual bool allowCommand(std::uint16_t opcode, std::uint8_t vehicleId,
                            const std::uint8_t* args, std::uint16_t argLen,
                            bool authVerified) = 0;
};

//! 上行管線回呼介面（執行指令、中止與送出 ACK 邏輯封包）
class IUplinkSink {
 public:
  virtual ~IUplinkSink() = default;
  virtual void onAbort(std::uint32_t cmdCounter, bool firstExecution) = 0;
  virtual void onCommand(const Codec::DecodedCmd& cmd) = 0;
  virtual void onEmitAck(const std::uint8_t* logicalPkt, std::size_t len) = 0;
  virtual void onDeframeError(Components::DeframeStatus status, std::size_t rawLen) {
    (void)status;
    (void)rawLen;
  }
  virtual void onRejected(PipelineStatus status, std::uint16_t opcode,
                          std::uint32_t cmdCounter) {
    (void)status;
    (void)opcode;
    (void)cmdCounter;
  }
};

class UplinkPipelineCore {
 public:
  UplinkPipelineCore(UplinkAuthCore& auth, IUplinkPolicy& policy, IUplinkSink& sink);

  void setVehicleId(std::uint8_t vehicleId) { m_vehicleId = vehicleId; }
  std::uint8_t vehicleId() const { return m_vehicleId; }

  void setAckApid(std::uint16_t apid) { m_ackApid = apid; }
  std::uint16_t ackApid() const { return m_ackApid; }

  //! 處理一包來自 linkDriver.dataOut 的原始空中幀。
  //! 只有通過解幀＋HMAC＋防重放＋白名單的指令才會執行並送出 ACK（type=0x05）。
  PipelineStatus processFrame(const std::uint8_t* rawFrame, std::size_t rawLen,
                              double t_s, std::uint8_t bootCount);

  bool abortLatched() const { return m_abortLatched; }
  std::uint32_t abortExecCount() const { return m_abortExecCount; }
  std::uint32_t abortRetryCount() const { return m_abortRetryCount; }
  std::uint32_t acceptedCount() const { return m_acceptedCount; }
  std::uint32_t rejectedCount() const { return m_rejectedCount; }
  std::uint32_t replayCount() const { return m_replayCount; }
  std::uint32_t authFailCount() const { return m_authFailCount; }
  std::uint32_t deframeErrorCount() const { return m_deframeErrorCount; }
  std::uint32_t ackSentCount() const { return m_ackSentCount; }

 private:
  void emitAck(std::uint32_t ackedSeq, std::uint16_t opcode, Codec::AckStatus status,
               double t_s, std::uint8_t bootCount);

  UplinkAuthCore& m_auth;
  IUplinkPolicy& m_policy;
  IUplinkSink& m_sink;
  std::uint8_t m_vehicleId = static_cast<std::uint8_t>(Components::FrameSource::DS);
  std::uint16_t m_ackApid = Codec::kApidUplinkAck;
  std::uint32_t m_ackSeq = 0;
  bool m_abortLatched = false;
  std::uint32_t m_abortExecCount = 0;
  std::uint32_t m_abortRetryCount = 0;
  std::uint32_t m_acceptedCount = 0;
  std::uint32_t m_rejectedCount = 0;
  std::uint32_t m_replayCount = 0;
  std::uint32_t m_authFailCount = 0;
  std::uint32_t m_deframeErrorCount = 0;
  std::uint32_t m_ackSentCount = 0;
};

}  // namespace UplinkAuth

#endif
