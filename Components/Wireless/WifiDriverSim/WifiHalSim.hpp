// ======================================================================
// \title  WifiHalSim.hpp
// \author 無線組（Viktor）
// \brief  IWifiHal 的模擬後端（供主機測試與 SIL 使用；不讀 truth／飛行狀態）。
// ======================================================================
#ifndef WIRELESS_WIFIHALSIM_HPP
#define WIRELESS_WIFIHALSIM_HPP

#include <cstdint>
#include <deque>
#include <vector>

#include "Components/Wireless/WifiDriver/IWifiHal.hpp"

namespace Components {

class WifiHalSim final : public IWifiHal {
 public:
  WifiHalSim() = default;

  bool stackStart(const WifiRadioConfig& cfg) override;
  bool stackAlive() override;
  bool selftest() override;
  bool linkUp() override;
  bool send(const uint8_t* data, uint32_t len) override;
  int32_t pollRecv(uint8_t* data, uint32_t maxLen) override;
  int8_t rssi_dBm() override;
  bool requestReconnect() override;

  //! 每拍呼叫：把本拍可送槽數恢復為 simTxSlotsPerTick，並推進自動斷線／重連計數
  void advance();

  void setStackStartOk(bool ok) { m_stackStartOk = ok; }
  void setStackAlive(bool alive) { m_stackAlive = alive; }
  void setSelftestOk(bool ok) { m_selftestOk = ok; }
  void setAssociated(bool assoc) { m_associated = assoc; }
  void setPeerAvailable(bool peer) { m_peerAvailable = peer; }
  void setSendSlotsPerTick(int slots) {
    m_sendSlotsPerTick = slots;
    m_sendSlots = slots;
  }
  void setAutoLink(uint32_t dropEveryTicks, uint32_t reconnectAfterTicks) {
    m_dropEveryTicks = dropEveryTicks;
    m_reconnectAfterTicks = reconnectAfterTicks;
    m_linkTickCounter = 0u;
  }
  void setAutoReconnectOnRequest(bool en) { m_autoReconnectOnRequest = en; }
  void setReconnectOk(bool ok) { m_reconnectOk = ok; }
  void setLoopback(bool loop) { m_loopback = loop; }
  void setRssi(int8_t rssi) { m_rssi = rssi; }
  void injectRx(const uint8_t* data, uint32_t len);

  const WifiRadioConfig& lastConfig() const { return m_cfg; }
  uint32_t sentCount() const { return m_sentCount; }
  uint32_t lastSentLen() const { return static_cast<uint32_t>(m_lastSent.size()); }
  const uint8_t* lastSent() const { return m_lastSent.empty() ? nullptr : m_lastSent.data(); }
  bool learnedPeer() const { return m_learnedPeer; }
  uint32_t reconnectRequests() const { return m_reconnectRequests; }

 private:
  WifiRadioConfig m_cfg{};
  bool m_started = false;
  bool m_stackStartOk = true;
  bool m_stackAlive = true;
  bool m_selftestOk = true;
  bool m_associated = false;
  bool m_peerAvailable = false;
  bool m_loopback = false;
  bool m_learnedPeer = false;
  bool m_autoReconnectOnRequest = false;
  bool m_reconnectOk = true;
  int m_sendSlotsPerTick = 4;
  int m_sendSlots = 4;
  int8_t m_rssi = -50;
  uint32_t m_sentCount = 0;
  uint32_t m_reconnectRequests = 0;
  uint32_t m_dropEveryTicks = 0;
  uint32_t m_reconnectAfterTicks = 0;
  uint32_t m_linkTickCounter = 0;
  std::vector<uint8_t> m_lastSent;
  std::deque<std::vector<uint8_t>> m_rxQueue;
};

}  // namespace Components

#endif
