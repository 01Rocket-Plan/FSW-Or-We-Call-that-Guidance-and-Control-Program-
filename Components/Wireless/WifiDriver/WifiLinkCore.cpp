// WifiLinkCore：UDP 一幀一包（逐包保邊界）＋掉線處理＋非阻塞重連退避。行為說明見 WifiLinkCore.hpp 檔頭。
#include "Components/Wireless/WifiDriver/WifiLinkCore.hpp"

#include <cstring>

namespace Components {

uint8_t WifiLinkCore::clampChannel(uint8_t ch, WifiHalMode mode) {
  if (mode == WifiHalMode::SOFT_AP) {
    if (ch < 1u) return 1u;
    if (ch > 13u) return 13u;
    return ch;
  }
  // STA：0 表示交給堆疊／AP；非 0 時夾到 1–13
  if (ch == 0u) return 0u;
  if (ch > 13u) return 13u;
  return ch;
}

int8_t WifiLinkCore::clampTxPower(int8_t dBm) {
  if (dBm < kWifiTxPowerMinEsp32_dBm) return kWifiTxPowerMinEsp32_dBm;
  if (dBm > kWifiTxPowerMaxEsp32_dBm) return kWifiTxPowerMaxEsp32_dBm;
  return dBm;
}

WifiRadioConfig clampWifiConfig(const WifiRadioConfig& in) {
  WifiRadioConfig c = in;
  if (c.hwModel != WifiHwKind::ESP32_INTERNAL_WIFI && c.hwModel != WifiHwKind::UNSUPPORTED) {
    c.hwModel = WifiHwKind::UNSUPPORTED;
  }
  if (c.mode != WifiHalMode::STA && c.mode != WifiHalMode::SOFT_AP) {
    c.mode = WifiHalMode::STA;
  }
  c.channel = WifiLinkCore::clampChannel(c.channel, c.mode);
  c.txPower_dBm = WifiLinkCore::clampTxPower(c.txPower_dBm);
  return c;
}

bool isValidStaticIpConfig(uint32_t staticIp, uint32_t subnetMask, uint32_t gatewayIp) {
  // staticIp == 0 表示沿用 DHCP，不需靜態 IP 欄位檢查
  if (staticIp == 0u) {
    return true;
  }
  // 遮罩不可為 0，不可為 /32 或 /31（須保留非網段／非廣播之一般主機位址）
  if (subnetMask == 0u || subnetMask == 0xFFFFFFFFu || subnetMask == 0xFFFFFFFEu) {
    return false;
  }
  // 檢查遮罩為連續前導 1（hostMask = ~subnetMask 必為 2^k - 1）
  const uint32_t hostMask = ~subnetMask;
  if ((hostMask & (hostMask + 1u)) != 0u) {
    return false;
  }
  // staticIp 不可為網段位址或廣播位址
  const uint32_t ipHost = staticIp & hostMask;
  if (ipHost == 0u || ipHost == hostMask) {
    return false;
  }
  // 若有設閘道（gatewayIp != 0）：不可等於 staticIp、必須同子網、且不可為網段／廣播位址
  if (gatewayIp != 0u) {
    if (gatewayIp == staticIp) {
      return false;
    }
    if ((gatewayIp & subnetMask) != (staticIp & subnetMask)) {
      return false;
    }
    const uint32_t gwHost = gatewayIp & hostMask;
    if (gwHost == 0u || gwHost == hostMask) {
      return false;
    }
  }
  return true;
}

WifiLinkCore::WifiLinkCore(IWifiHal& hal, IWifiCredStore& creds) : m_hal(hal), m_creds(creds) {}

bool WifiLinkCore::configure(const WifiRadioConfig& cfg) {
  if (!isValidStaticIpConfig(cfg.staticIp, cfg.subnetMask, cfg.gatewayIp)) {
    return false;
  }
  m_cfg = clampWifiConfig(cfg);
  return true;
}

bool WifiLinkCore::fillCreds() {
  char ssid[kWifiSsidMax] = {0};
  char pass[kWifiPassMax] = {0};
  if (!m_creds.getSsid(ssid, sizeof(ssid)) || ssid[0] == '\0') return false;
  // 不支援無密碼 Open WiFi：空密碼一律拒絕
  if (!m_creds.getPassword(pass, sizeof(pass)) || pass[0] == '\0') return false;
  std::strncpy(m_cfg.ssid, ssid, sizeof(m_cfg.ssid) - 1);
  m_cfg.ssid[sizeof(m_cfg.ssid) - 1] = '\0';
  std::strncpy(m_cfg.password, pass, sizeof(m_cfg.password) - 1);
  m_cfg.password[sizeof(m_cfg.password) - 1] = '\0';
  return true;
}

bool WifiLinkCore::init() {
  m_txLen = 0;
  m_txDoneFlag = false;
  m_txAbortedFlag = false;
  m_rxRd = 0;
  m_rxCount = 0;
  m_linkUp = false;
  m_started = false;
  m_reconnect.onConnected();
  if (!isValidStaticIpConfig(m_cfg.staticIp, m_cfg.subnetMask, m_cfg.gatewayIp)) {
    return false;
  }
  m_cfg = clampWifiConfig(m_cfg);
  // 備用 MCU（或明確標 UNSUPPORTED）沒有 WiFi：不啟動堆疊
  if (m_cfg.hwModel != WifiHwKind::ESP32_INTERNAL_WIFI) {
    return false;
  }
  if (!fillCreds()) {
    return false;
  }
  m_started = m_hal.stackStart(m_cfg);
  return m_started;
}

bool WifiLinkCore::selftestLoopback() { return m_started && m_hal.stackAlive() && m_hal.selftest(); }

bool WifiLinkCore::ready() { return m_started && m_hal.stackAlive(); }

void WifiLinkCore::onLinkChange(bool up) {
  if (up == m_linkUp) return;
  m_linkUp = up;
  if (up) {
    ++m_linkUpCount;
    m_reconnect.onConnected();
    return;
  }
  ++m_linkDownCount;
  if (m_txLen > 0) {
    ++m_txAbortedOnLinkLoss;
    m_txAbortedFlag = true;
    m_txLen = 0;
  }
  // 不把斷線前尚未讀走的上行資料報跨關聯留用：清 RX 槽環
  m_rxRd = 0;
  m_rxCount = 0;
}

void WifiLinkCore::service() { serviceImpl(false, 0u); }

void WifiLinkCore::service(uint64_t now_ms) { serviceImpl(true, now_ms); }

void WifiLinkCore::serviceImpl(bool withTime, uint64_t now_ms) {
  if (!m_started) return;
  onLinkChange(m_hal.linkUp());
  // 尚未關聯時仍要輪詢：learnPeerFromRx 可能在此學會對端並把鏈路拉起來。
  // 學會之後這一包照常入槽；若仍未關聯則丟棄、不計 rxFrames（不跨關聯拼接）。
  if (!m_linkUp) {
    uint8_t buf[kWifiMaxFrame];
    for (int k = 0; k < 16; ++k) {
      const int32_t raw = m_hal.pollRecv(buf, static_cast<uint32_t>(sizeof(buf)));
      if (raw <= 0) break;
      onLinkChange(m_hal.linkUp());
      if (!m_linkUp) continue;
      const uint32_t n = static_cast<uint32_t>(raw);
      if (n > kWifiMaxFrame || !enqueueRx(buf, n)) {
        ++m_rxOverflowDrops;
      } else {
        ++m_rxFrames;
      }
    }
    if (!m_linkUp) {
      if (withTime && m_cfg.mode == WifiHalMode::STA) {
        m_reconnect.onDisconnected(now_ms);
        if (m_reconnect.shouldAttempt(now_ms)) {
          // 只有 HAL 確實接受非阻塞重連請求（回傳 true）才遞增計數並推進退避
          if (m_hal.requestReconnect()) {
            m_reconnect.recordAttempt(now_ms);
          }
          onLinkChange(m_hal.linkUp());
        }
      }
      if (!m_linkUp) return;
    }
  }
  flushTx();
  pollRx();
}

int32_t WifiLinkCore::writeFrame(const uint8_t* data, uint32_t len) {
  if (m_started) onLinkChange(m_hal.linkUp());
  if (data == nullptr || len == 0u || len > kWifiMaxFrame) return 0;
  if (!m_started || !m_linkUp) {
    ++m_noLinkDrops;
    return 0;
  }
  if (m_txLen > 0) {
    ++m_busyDrops;
    return 0;
  }
  for (uint32_t i = 0; i < len; ++i) m_txBuf[i] = data[i];
  m_txDoneFlag = false;
  m_txAbortedFlag = false;
  m_txLen = len;
  flushTx();
  return static_cast<int32_t>(len);
}

void WifiLinkCore::flushTx() {
  if (m_txLen == 0) return;
  if (!m_hal.send(m_txBuf, m_txLen)) {
    return;  // 忙：下一拍 service() 再試
  }
  ++m_framesFullySent;
  m_txDoneFlag = true;
  m_txLen = 0;
}

bool WifiLinkCore::takeTxDone() {
  const bool f = m_txDoneFlag;
  m_txDoneFlag = false;
  return f;
}

void WifiLinkCore::abortTx() {
  if (m_txLen > 0) {
    ++m_txAbortedOnTimeout;
    m_txLen = 0;
  }
  m_txDoneFlag = false;
  m_txAbortedFlag = false;
}

bool WifiLinkCore::takeTxAborted() {
  const bool f = m_txAbortedFlag;
  m_txAbortedFlag = false;
  return f;
}

bool WifiLinkCore::enqueueRx(const uint8_t* data, uint32_t len) {
  if (data == nullptr || len == 0u || len > kWifiMaxFrame || m_rxCount >= kRxSlotCount) {
    return false;
  }
  const uint32_t wr = (m_rxRd + m_rxCount) % kRxSlotCount;
  RxSlot& slot = m_rxSlots[wr];
  for (uint32_t i = 0; i < len; ++i) {
    slot.data[i] = data[i];
  }
  slot.len = static_cast<uint16_t>(len);
  ++m_rxCount;
  return true;
}

void WifiLinkCore::pollRx() {
  uint8_t buf[kWifiMaxFrame];
  for (int k = 0; k < 16; ++k) {
    const int32_t raw = m_hal.pollRecv(buf, static_cast<uint32_t>(sizeof(buf)));
    if (raw <= 0) return;
    const uint32_t n = static_cast<uint32_t>(raw);
    if (n > kWifiMaxFrame) {
      ++m_rxOverflowDrops;
      continue;
    }
    if (!enqueueRx(buf, n)) {
      ++m_rxOverflowDrops;
      continue;
    }
    ++m_rxFrames;
  }
}

int32_t WifiLinkCore::readBytes(uint8_t* data, uint32_t maxLen) {
  if (data == nullptr || maxLen == 0u || m_rxCount == 0u) return 0;
  const RxSlot& slot = m_rxSlots[m_rxRd];
  const uint32_t n = static_cast<uint32_t>(slot.len);
  m_rxRd = (m_rxRd + 1u) % kRxSlotCount;
  --m_rxCount;
  if (n == 0u || n > maxLen) {
    // 超過呼叫端緩衝上限：整包安全丟棄並計數，不拆包也不合併
    ++m_rxOverflowDrops;
    return 0;
  }
  for (uint32_t i = 0; i < n; ++i) {
    data[i] = slot.data[i];
  }
  return static_cast<int32_t>(n);
}

}  // namespace Components
