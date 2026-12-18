// ======================================================================
// \title  UplinkAuth.hpp
// \brief  UplinkAuth F´ 外殼（Base ID 0x8300）：解幀 → HMAC/防重放 → 白名單 → 冪等中止 → ACK。
// ======================================================================
#ifndef COMPONENTS_WIRELESS_UPLINKAUTH_UPLINKAUTH_HPP
#define COMPONENTS_WIRELESS_UPLINKAUTH_UPLINKAUTH_HPP

#include "Components/Wireless/UplinkAuth/IAuthNvStore.hpp"
#include "Components/Wireless/UplinkAuth/UplinkAuthComponentAc.hpp"
#include "Components/Wireless/UplinkAuth/UplinkAuthCore.hpp"
#include "Components/Wireless/UplinkAuth/UplinkPipelineCore.hpp"
#include "Components/Wireless/UplinkAuth/whitelist/WhitelistGate.hpp"
#include "Components/Wireless/UplinkAuth/whitelist/WhitelistSimTable.hpp"

#include <cstddef>
#include <cstdint>

namespace Components {

class UplinkAuth final : public UplinkAuthComponentBase,
                         private ::UplinkAuth::IUplinkPolicy,
                         private ::UplinkAuth::IUplinkSink,
                         private ::UplinkAuth::Whitelist::ICmdSink,
                         private ::UplinkAuth::Whitelist::IGateEventSink {
 public:
  UplinkAuth(const char* compName, ::UplinkAuth::IAuthNvStore& store);
  ~UplinkAuth() override = default;

  //! 啟動後從 IAuthNvStore 載入防重放計數與 PSK（若無 PSK 則 fail-closed 並發事件）
  void configure();

  //! 查詢是否已閂鎖中止（供拓樸／測試讀取）
  bool abortLatched() const { return m_pipeline.abortLatched(); }
  std::uint32_t acceptedCount() const { return m_pipeline.acceptedCount(); }
  std::uint32_t rejectedCount() const { return m_pipeline.rejectedCount(); }
  std::uint32_t ackSentCount() const { return m_pipeline.ackSentCount(); }

 private:
  void parameterUpdated(FwPrmIdType id) override;
  void parametersLoaded() override;
  void loadParams();

  void dataIn_handler(FwIndexType portNum, Fw::Buffer& data,
                      const ComCfg::FrameContext& context) override;
  void modeIn_handler(FwIndexType portNum,
                      const RocketTypes::FlightModeId& mode) override;

  // IUplinkPolicy
  bool allowCommand(std::uint16_t opcode, std::uint8_t vehicleId,
                    const std::uint8_t* args, std::uint16_t argLen,
                    bool authVerified) override;

  // IUplinkSink
  void onAbort(std::uint32_t cmdCounter, bool firstExecution) override;
  void onCommand(const ::UplinkAuth::Codec::DecodedCmd& cmd) override;
  void onEmitAck(const std::uint8_t* logicalPkt, std::size_t len) override;
  void onDeframeError(DeframeStatus status, std::size_t rawLen) override;
  void onRejected(::UplinkAuth::PipelineStatus status, std::uint16_t opcode,
                  std::uint32_t cmdCounter) override;

  // Whitelist sinks
  void onCommand(const ::UplinkAuth::Whitelist::CmdView& cmd) override;
  void onCmdRejected(const ::UplinkAuth::Whitelist::CmdView& cmd,
                     ::UplinkAuth::Whitelist::DenyReason reason) override;

  void publishTelemetry();
  double nowSeconds();

  ::UplinkAuth::UplinkAuthCore m_auth;
  ::UplinkAuth::Whitelist::WhitelistSimTable m_whitelistTable;
  ::UplinkAuth::Whitelist::WhitelistGate m_whitelistGate;
  ::UplinkAuth::UplinkPipelineCore m_pipeline;
  RocketTypes::FlightModeId m_currentMode;
  bool m_paramsLoaded;
  std::uint8_t m_bootCount;
  std::uint8_t m_ackBuf[WirelessPkt::kHeaderBytes + ::UplinkAuth::Codec::kAckPayloadBytes];
};

}  // namespace Components

#endif
