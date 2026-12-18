// ======================================================================
// \title  WifiReconnectLogic.hpp
// \author 無線組（Viktor）
// \brief  WiFi STA 非阻塞重連退避純邏輯（指數退避＋上限）。
//
//   純 C++14，不依賴 ESP-IDF、不 sleep、不讀系統時鐘；時間由呼叫端傳入（ms）。
//   控制迴圈／rate group 絕不阻塞等待連線；斷線後由事件回呼或獨立任務搭配本退避
//   邏輯排程下一次非阻塞重連請求。
// ======================================================================
#ifndef WIRELESS_WIFIRECONNECTLOGIC_HPP
#define WIRELESS_WIFIRECONNECTLOGIC_HPP

#include <cstdint>

namespace Components {

//! 重連退避設定（ms）
struct WifiReconnectConfig {
  uint32_t initialBackoff_ms = 500u;  //!< 首次重連等待（0＝停用自動重連）
  uint32_t maxBackoff_ms = 5000u;     //!< 退避上限（ms）
};

//! 非阻塞重連狀態機（純邏輯，時間由呼叫端傳入）
class WifiReconnectLogic {
 public:
  void configure(const WifiReconnectConfig& cfg) {
    m_cfg = cfg;
    if (m_cfg.initialBackoff_ms > 0u && m_cfg.maxBackoff_ms < m_cfg.initialBackoff_ms) {
      m_cfg.maxBackoff_ms = m_cfg.initialBackoff_ms;
    }
  }

  const WifiReconnectConfig& config() const { return m_cfg; }

  //! 斷線時呼叫（已排程重連時重複呼叫為冪等，不會重設退避）
  void onDisconnected(uint64_t now_ms) {
    if (m_cfg.initialBackoff_ms == 0u || m_pending) {
      return;
    }
    m_pending = true;
    m_backoff_ms = m_cfg.initialBackoff_ms;
    m_nextAttempt_ms = now_ms + static_cast<uint64_t>(m_backoff_ms);
  }

  //! 恢復關聯時呼叫：清除待重連狀態並重置退避
  void onConnected() {
    m_pending = false;
    m_backoff_ms = 0u;
    m_nextAttempt_ms = 0u;
  }

  //! 目前是否到點可發出一次非阻塞重連請求
  bool shouldAttempt(uint64_t now_ms) const {
    return m_pending && m_cfg.initialBackoff_ms > 0u && now_ms >= m_nextAttempt_ms;
  }

  //! 已送出一次重連請求後呼叫：遞增計數並計算下一次退避（指數退避、不超過上限）
  void recordAttempt(uint64_t now_ms) {
    if (!m_pending) {
      return;
    }
    ++m_reconnectCount;
    uint64_t next = static_cast<uint64_t>(m_backoff_ms) * 2u;
    if (next == 0u) {
      next = m_cfg.initialBackoff_ms;
    }
    if (next > static_cast<uint64_t>(m_cfg.maxBackoff_ms)) {
      next = m_cfg.maxBackoff_ms;
    }
    m_backoff_ms = static_cast<uint32_t>(next);
    m_nextAttempt_ms = now_ms + static_cast<uint64_t>(m_backoff_ms);
  }

  void resetCounts() { m_reconnectCount = 0u; }

  bool pending() const { return m_pending; }
  uint32_t backoffMs() const { return m_backoff_ms; }
  uint64_t nextAttemptMs() const { return m_nextAttempt_ms; }
  uint32_t reconnectCount() const { return m_reconnectCount; }

 private:
  WifiReconnectConfig m_cfg{};
  bool m_pending = false;
  uint32_t m_backoff_ms = 0u;
  uint64_t m_nextAttempt_ms = 0u;
  uint32_t m_reconnectCount = 0u;
};

}  // namespace Components

#endif
