// ======================================================================
// \title  WifiLinkCore.hpp
// \author 無線組（Viktor）
// \brief  WiFi 傳輸層核心：把 RfDriverCore 的 IRfBus（整幀寫／逐包讀）接到 UDP。
//
//   100 m 任務主鏈（2026-12-18 決定）：地面站當 WiFi AP（預設 192.168.4.1），
//   箭上與相機 ESP32 當 STA（固定靜態 IP、各自送往地面不同 UDP 埠）。
//   備用 MCU STM32WB55CGU6 沒有 WiFi，型號 UNSUPPORTED 時 init 失敗。
//   上層（Framer／ComQueue／既有上行路徑）維持不變：
//     ComQueue → Framer 幀 → RfDriverCore（共用）→ WifiLinkCore（本檔）
//       → IWifiHal → 平台 WiFi 堆疊（ESP-IDF esp_wifi + lwIP UDP）
//
//   承載與邊界：一個 UDP 資料報恰好一幀，不加私有切片頭（幀上限 512 B；正式
//   Framer 幀 ≤255 B）。RX 採固定槽位環形緩衝（無堆積配置），readBytes() 每次
//   最多彈出一包完整資料報，絕不把多包小資料報黏成一包；超長或環滿時整包丟棄
//   並計入 rxOverflowDrops，不破壞既有排隊資料報。
//
//   掉線與重連（下行不重傳、丟了計數、永不阻塞控制迴圈）：
//     - 沒有關聯／沒有對端 → writeFrame 回 0，RfDriverCore 記 TX_FAIL，
//       本層另記 noLinkDrops。不阻塞、不排隊等重連。
//     - STA 斷線由 WifiReconnectLogic 依指數退避呼叫 IWifiHal::requestReconnect()
//       （非阻塞）；只有 requestReconnect() 回傳 true 時才遞增重連次數並推進退避。
//     - HAL／socket 暫時無法送出 → 本幀留在 pending，下一拍 service() 再試；
//       未送完前新幀回 0（忙，丟，計 busyDrops）。外殼 popFrame 先看 txPending()。
//     - 關聯中斷 → 送到一半的幀丟掉並通知 Core（takeTxAborted）；不跨關聯拼接。
//     - ready()＝協定堆疊活著（不是「已關聯」）：未關聯是常態，不能讓
//       RfDriverCore 因此進 FAULT。
//
//   安全：SSID／密碼只從 IWifiCredStore（NVS／外部設定或測試假值）載入；
//   不支援無密碼 Open WiFi（空密碼一律拒絕）。密碼不寫進日誌、事件或遙測。
//
//   純 C++14，不 include 任何平台 HAL，不 sleep、不讀系統時間；主機可測。
// ======================================================================
#ifndef WIRELESS_WIFILINKCORE_HPP
#define WIRELESS_WIFILINKCORE_HPP

#include <cstdint>

#include "Components/Wireless/RfDriver/RfDriverCore.hpp"
#include "Components/Wireless/WifiDriver/IWifiHal.hpp"
#include "Components/Wireless/WifiDriver/WifiCredStore.hpp"
#include "Components/Wireless/WifiDriver/WifiReconnectLogic.hpp"

namespace Components {

//! 一幀最大長度（與 RfDriverCore 的 m_frameBuf 一致）
constexpr uint32_t kWifiMaxFrame = 512u;
//! ESP32 WiFi TX 功率合理範圍（dBm）；HAL 可視板級限制再夾
constexpr int8_t kWifiTxPowerMinEsp32_dBm = 8;
constexpr int8_t kWifiTxPowerMaxEsp32_dBm = 20;

//! 把設定值夾在該模式能接受的範圍。UNSUPPORTED 型號維持原樣（init 會失敗）。
WifiRadioConfig clampWifiConfig(const WifiRadioConfig& in);

//! 檢查 STA 靜態 IP／遮罩／閘道是否合法（位址格式為 (a<<24)|(b<<16)|(c<<8)|d）。
//! staticIp == 0 表示沿用 DHCP，一律合法。
//! staticIp != 0 時要求：
//!   - subnetMask 非 0、為連續前導 1 遮罩，且至少保留一般主機位（非 /31、/32）
//!   - staticIp 不得為該子網的網段位址或廣播位址
//!   - 若 gatewayIp != 0：不得等於 staticIp、必須與 staticIp 同子網、且不得為網段或廣播位址
bool isValidStaticIpConfig(uint32_t staticIp, uint32_t subnetMask, uint32_t gatewayIp);

//! 同時是 RfDriverCore 的 IRfTxDoneSource：WiFi 不套 LoRa 空中時間，
//! UDP 送出成功即視為 TxDone。
class WifiLinkCore final : public IRfBus, public IRfTxDoneSource {
 public:
  //! RX 固定資料報槽數（每槽上限 kWifiMaxFrame，零堆積配置、逐包保邊界）
  static constexpr uint32_t kRxSlotCount = 4u;

  WifiLinkCore(IWifiHal& hal, IWifiCredStore& creds);

  //! 套用無線設定；若靜態 IP／遮罩／閘道不合法則拒絕並保留原本安全設定，回傳 false。
  bool configure(const WifiRadioConfig& cfg);
  const WifiRadioConfig& config() const { return m_cfg; }
  void configureReconnect(const WifiReconnectConfig& cfg) { m_reconnect.configure(cfg); }
  const WifiReconnectLogic& reconnectLogic() const { return m_reconnect; }

  // ---- IRfBus（RfDriverCore 呼叫）
  bool init() override;
  int32_t writeFrame(const uint8_t* data, uint32_t len) override;
  //! 每次最多彈出一包完整 UDP 資料報；不合併多包。若該包長度 > maxLen 則安全丟棄並計數。
  int32_t readBytes(uint8_t* data, uint32_t maxLen) override;
  bool selftestLoopback() override;
  bool ready() override;

  // ---- IRfTxDoneSource
  bool takeTxDone() override;
  bool takeTxAborted() override;
  void abortTx() override;
  bool usesLoraAirtime() const override { return false; }

  //! 每拍呼叫一次（外殼在 RfDriverCore.tick 之前）：追蹤關聯變化、續送、收包。
  //! 不傳時間版本（相容舊呼叫端）：不驅動退避計時器。
  void service();
  //! 傳入單調毫秒時間版本：STA 未關聯時依指數退避發起非阻塞重連。
  void service(uint64_t now_ms);

  // ---- 遙測
  bool linkUp() const { return m_linkUp; }
  uint8_t channel() const { return m_cfg.channel; }
  int8_t txPower() const { return m_cfg.txPower_dBm; }
  int8_t rssi() { return m_hal.rssi_dBm(); }
  uint32_t linkUpCount() const { return m_linkUpCount; }
  uint32_t linkDownCount() const { return m_linkDownCount; }
  uint32_t reconnectCount() const { return m_reconnect.reconnectCount(); }
  uint32_t noLinkDrops() const { return m_noLinkDrops; }
  uint32_t busyDrops() const { return m_busyDrops; }
  uint32_t txAbortedOnLinkLoss() const { return m_txAbortedOnLinkLoss; }
  uint32_t framesFullySent() const { return m_framesFullySent; }
  uint32_t rxFrames() const { return m_rxFrames; }
  uint32_t rxOverflowDrops() const { return m_rxOverflowDrops; }
  uint32_t rxQueuedFrames() const { return m_rxCount; }
  bool txPending() const { return m_txLen > 0; }
  uint32_t txAbortedOnTimeout() const { return m_txAbortedOnTimeout; }

  //! 供測試直接驗證夾取
  static uint8_t clampChannel(uint8_t ch, WifiHalMode mode);
  static int8_t clampTxPower(int8_t dBm);

 private:
  struct RxSlot {
    uint8_t data[kWifiMaxFrame];
    uint16_t len;
  };

  void serviceImpl(bool withTime, uint64_t now_ms);
  void flushTx();
  void pollRx();
  void onLinkChange(bool up);
  bool enqueueRx(const uint8_t* data, uint32_t len);
  bool fillCreds();

  IWifiHal& m_hal;
  IWifiCredStore& m_creds;
  WifiRadioConfig m_cfg{};
  WifiReconnectLogic m_reconnect{};
  bool m_started = false;
  bool m_linkUp = false;

  uint8_t m_txBuf[kWifiMaxFrame]{};
  uint32_t m_txLen = 0;
  bool m_txDoneFlag = false;
  bool m_txAbortedFlag = false;

  RxSlot m_rxSlots[kRxSlotCount]{};
  uint32_t m_rxRd = 0;
  uint32_t m_rxCount = 0;

  uint32_t m_linkUpCount = 0;
  uint32_t m_linkDownCount = 0;
  uint32_t m_noLinkDrops = 0;
  uint32_t m_busyDrops = 0;
  uint32_t m_txAbortedOnLinkLoss = 0;
  uint32_t m_txAbortedOnTimeout = 0;
  uint32_t m_framesFullySent = 0;
  uint32_t m_rxFrames = 0;
  uint32_t m_rxOverflowDrops = 0;
};

}  // namespace Components

#endif
