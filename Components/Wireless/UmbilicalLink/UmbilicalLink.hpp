// ======================================================================
// \title  UmbilicalLink.hpp
// \brief  箭體 ↔ 發射架 臍帶鏈路 F´ 外殼（DsMcu，Base ID 0x8500，#37-3）。
//         邏輯全部在 PadLink::UmbilicalLinkCore；本檔只做 F´ 埠／參數／遙測轉接。
//
// 安全語意（fail-safe）：
//   - 未接 bitIn 時 m_haveBit=false → computeReady() 恆為 false。
//   - 未接 uartOut／uartIn（PINMAP 預留 UART2 GPIO47／48，延後處理）時，
//     寫入回 0（僅計 WriteFailures，不報錯），padLinkOk 恆為 false。
//   - 待 MCU/us-nogo-ignition-interlock 合併後，於本外殼補 usGoIn_handler
//     與 usGoMaxAge_s 參數載入，並在 DsMcu 拓樸接上 dsBreakwire.usGoOut -> umbilicalLink.usGoIn。
// ======================================================================
#ifndef COMPONENTS_WIRELESS_UMBILICALLINK_HPP
#define COMPONENTS_WIRELESS_UMBILICALLINK_HPP

#include "Components/Wireless/UmbilicalLink/UmbilicalLinkComponentAc.hpp"
#include "Components/Wireless/UmbilicalLink/UmbilicalLinkCore.hpp"

namespace Components {

class UmbilicalLink final : public UmbilicalLinkComponentBase, private PadLink::IUmbilicalUart {
 public:
  explicit UmbilicalLink(const char* compName, std::uint8_t bootCount = 0);
  ~UmbilicalLink() override = default;

  // 唯讀檢視（供單元測試與診斷使用）
  std::uint32_t sentFrames() const { return m_core.sentFrames(); }
  std::uint32_t writeFailures() const { return m_core.writeFailures(); }
  std::uint32_t rxFrames() const { return m_core.rxFrames(); }
  std::uint32_t rxCrcErrors() const { return m_core.rxCrcErrors(); }
  bool ready(F64 now_s) const { return m_core.computeReady(now_s); }
  bool padLinkOk(F64 now_s) const { return m_core.padLinkOk(now_s); }

 private:
  // ---- F´ 輸入埠
  void schedIn_handler(FwIndexType portNum, U32 context) override;
  void modeIn_handler(FwIndexType portNum, const RocketTypes::FlightModeId& mode) override;
  void bitIn_handler(FwIndexType portNum, U16 bitFlags, F32 battV_V) override;
  void uartIn_handler(FwIndexType portNum, Fw::Buffer& fwBuffer) override;
  // TODO(#37-3 / MCU/us-nogo-ignition-interlock 合併後補)：
  //   void usGoIn_handler(FwIndexType portNum, bool go) override;

  // ---- F´ 參數
  void parameterUpdated(FwPrmIdType id) override;
  void parametersLoaded() override;
  void loadParams();

  // ---- PadLink::IUmbilicalUart
  int write(const std::uint8_t* data, std::size_t len) override;

  F64 nowSeconds();
  void publishOutputs(F64 now_s);

  PadLink::UmbilicalLinkCore m_core;
  bool m_paramsLoaded;
  //! 下行臍帶幀固定暫存區（零堆積配置；下游 BufferSend 須於呼叫內同步複製）
  U8 m_txBuf[PadLink::kMaxFrameBytes];
};

}  // namespace Components

#endif
