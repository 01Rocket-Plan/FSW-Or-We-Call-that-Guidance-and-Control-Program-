// ======================================================================
// \title  WifiDriverSim.hpp
// \author 無線組（Viktor）
// \brief  WiFi 傳輸 Sim F´ 外殼（Base ID 0x8980；內含 LinkDriverCore＋WifiLinkCore＋WifiHalSim）。
//
//   為什麼用不透明儲存（pimpl）：LinkDriverCore.hpp 的 Components::DrvState 與同拓樸
//   BaroDriverSim 用的 Bme680Core.hpp 同名，拓樸自動碼會把兩者放進同一個編譯單元。
//   本標頭不 include 任何 Core 標頭，把 Core／Link／Hal 放在 .cpp 的固定大小緩衝（不配置記憶體）。
//
//   埠集合與 WifiDriver／BleDriver 相同，可在部署拓樸以 LINK_PHY=WIFI（預設）
//   直接作為 linkDriver 實例。不得讀取任何 truth／飛行狀態。
// ======================================================================
#ifndef COMPONENTS_WIRELESS_WIFIDRIVERSIM_HPP
#define COMPONENTS_WIRELESS_WIFIDRIVERSIM_HPP

#include <cstddef>

#include "Components/Wireless/WifiDriverSim/WifiDriverSimComponentAc.hpp"

namespace Components {

class WifiDriverSimImpl;
class WifiHalSim;

class WifiDriverSim final : public WifiDriverSimComponentBase {
  friend class WifiDriverSimImpl;

 public:
  explicit WifiDriverSim(const char* compName);
  ~WifiDriverSim() override;

  WifiDriverSim(const WifiDriverSim&) = delete;
  WifiDriverSim& operator=(const WifiDriverSim&) = delete;

  //! 供測試／SIL 注入關聯、斷線、封包等情境（不讀 truth）
  WifiHalSim& hal();
  const WifiHalSim& hal() const;

  //! 設定每部署預設節點端點（prmDb 未存檔時生效；預設為 DsMcu 192.168.4.11:4211）
  void setNodeDefaults(U32 staticIp, U16 localPort, U16 peerPort, U32 peerIp = 0xC0A80401u,
                       U32 subnetMask = 0xFFFFFF00u, U32 gatewayIp = 0xC0A80401u);

  //! 供 SIL 摘要紀錄（唯讀）
  U32 sentFrames() const;
  U32 txDroppedCount() const;
  bool linkUp() const;
  U32 staticIp() const;
  U16 localPort() const;
  U16 peerPort() const;

  //! 每幾拍寫一次遙測。rg100Hz 下 100＝1 Hz
  static constexpr U32 kTlmEveryTicks = 100;
  //! WifiDriverSimImpl 的儲存上限（.cpp 以 static_assert 檢查）
  static constexpr std::size_t kImplBytes = 8192;

 private:
  void dataIn_handler(FwIndexType portNum, Fw::Buffer& data, const ComCfg::FrameContext& context) override;
  void run_handler(FwIndexType portNum, U32 context) override;

  void parameterUpdated(FwPrmIdType id) override;
  void parametersLoaded() override;
  void loadParams();

  F64 nowSeconds();
  void writeTlm();
  WifiDriverSimImpl& impl();
  const WifiDriverSimImpl& impl() const;

  alignas(std::max_align_t) U8 m_implStorage[kImplBytes];
  bool m_started;
  bool m_paramsLoaded;
  bool m_lastLinkUp;
  U32 m_tlmDiv;
  U32 m_restartCount;
  F64 m_faultSince_s;
  F64 m_faultRetry_s;
  U32 m_defaultStaticIp;
  U16 m_defaultLocalPort;
  U16 m_defaultPeerPort;
  U32 m_defaultPeerIp;
  U32 m_defaultSubnetMask;
  U32 m_defaultGatewayIp;
};

}  // namespace Components

#endif
