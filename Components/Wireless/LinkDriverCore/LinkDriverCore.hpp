// LinkDriverCore：載體中性無線鏈路驅動共用核心（WiFi／BLE 等傳輸層共用）
// 從已退役的 RfDriverCore 拆出，移除所有 LoRa 專屬邏輯（空中時間 ToA 與佔空比預算）。
// 握手：OFF → INIT → SELFTEST → READY／FAULT；各段截止由 LinkParams 設定。
// 不 sleep、不讀系統時間；now_s 由呼叫端（F´ 時間服務）傳入。
// 連續 N 次 txTimeout → FAULT。不含金鑰或任務門檻。
// TX 完成：
//   - 有 ILinkTxDoneSource（如 WifiLinkCore、BleLinkCore）：由傳輸層回報完成（takeTxDone）
//     或放棄（takeTxAborted）；超過 txTimeout_s 仍未完成 → 呼叫 abortTx() 並記 TX_TIMEOUT。
//   - 無 ILinkTxDoneSource（同步匯流排或簡化測試）：writeFrame 成功後下一拍視為送完。
#ifndef WIRELESS_LINKDRIVERCORE_HPP
#define WIRELESS_LINKDRIVERCORE_HPP

#include <cstdint>

namespace Components {

enum class DrvState : uint8_t { OFF = 0, INIT = 1, SELFTEST = 2, READY = 3, FAULT = 4 };

enum class LinkEvent : uint8_t {
  NONE = 0,
  INIT_OK = 1,
  SELFTEST_OK = 2,
  SELFTEST_FAIL = 3,
  READY = 4,
  PHASE_TIMEOUT = 5,
  TX_TIMEOUT = 6,
  TX_FAIL = 7,
  FAULT = 8,
};

struct LinkParams {
  uint32_t channel = 0;
  int32_t power_dBm = 0;
  double txTimeout_s = 1.0;
  double initDeadline_s = 2.0;
  double selftestDeadline_s = 2.0;
  double readyDeadline_s = 5.0;  // INIT→READY 總截止（含握手）
  uint32_t txTimeoutLimit = 3;   // 連續 N 次 → FAULT
};

//! LinkParams 是否有效：各逾時／截止時間非負且 txTimeoutLimit > 0
bool linkParamsValid(const LinkParams& p);

//! 選用：傳輸層回報「這一幀送完了／被放棄了」。和 ILinkBus 分開。
//!   - WiFi（WifiLinkCore）：UDP 資料報由 HAL 送出成功
//!   - BLE（BleLinkCore）：最後一片被 BLE HAL 收下
class ILinkTxDoneSource {
 public:
  virtual ~ILinkTxDoneSource() = default;
  //! 送完了就回 true 並清旗標（read-and-clear）
  virtual bool takeTxDone() = 0;
  //! 這一幀在傳輸層被放棄（例：送一半斷線）就回 true 並清旗標；Core 記 TX_FAIL／丟幀、不等逾時
  virtual bool takeTxAborted() { return false; }
  //! Core 判定 TX_TIMEOUT 時呼叫：傳輸層要放棄、清掉還沒送完的這一幀，之後才能再收新幀。
  virtual void abortTx() {}
};

class ILinkBus {
 public:
  virtual ~ILinkBus() = default;
  virtual bool init() = 0;
  virtual int32_t writeFrame(const uint8_t* data, uint32_t len) = 0;
  virtual int32_t readBytes(uint8_t* data, uint32_t maxLen) = 0;
  virtual bool selftestLoopback() = 0;
  virtual bool ready() = 0;
};

class ILinkSink {
 public:
  virtual ~ILinkSink() = default;
  virtual void onStateChange(DrvState from, DrvState to) = 0;
  virtual void onEvent(LinkEvent ev, uint32_t detail) = 0;
  virtual void onUplink(const uint8_t* data, uint32_t len) = 0;
  virtual void onComStatus(bool ready) = 0;
};

class ILinkTxQueue {
 public:
  virtual ~ILinkTxQueue() = default;
  virtual uint32_t popFrame(uint8_t* buf, uint32_t maxLen) = 0;
};

class LinkDriverCore {
 public:
  static constexpr uint32_t kMaxFrameBytes = 512u;

  LinkDriverCore(ILinkBus& bus, ILinkSink& sink, ILinkTxQueue& txq);

  //! 參數無效（見 linkParamsValid）時 start() 直接進 FAULT（detail 5）
  void configure(const LinkParams& p) { m_params = p; }
  //! 接上非同步 TX 完成來源（WifiLinkCore／BleLinkCore）；nullptr＝writeFrame 後下一拍視為完成
  void setTxDoneSource(ILinkTxDoneSource* src) { m_txDone = src; }
  void start();
  void tick(double now_s);

  DrvState state() const { return m_state; }
  uint32_t txTimeoutCount() const { return m_txTimeoutCount; }
  uint32_t txDroppedCount() const { return m_txDroppedCount; }
  uint32_t sentFrames() const { return m_sentFrames; }
  uint32_t consecutiveTxTimeouts() const { return m_consecTxTimeouts; }
  //! 正在送的這一包是否尚未完成
  bool txInFlight() const { return m_txInFlight; }

 private:
  void setState(DrvState s);
  void stepInit(double now_s);
  void stepSelftest(double now_s);
  void stepReady(double now_s);
  void stepTx(double now_s);
  void stepRx();
  void enterFault(LinkEvent ev, uint32_t detail);

  ILinkBus& m_bus;
  ILinkSink& m_sink;
  ILinkTxQueue& m_txq;
  LinkParams m_params{};

  DrvState m_state = DrvState::OFF;
  double m_stateEnter_s = 0.0;
  double m_start_s = 0.0;
  bool m_haveStart = false;

  bool m_txInFlight = false;
  double m_txStart_s = 0.0;
  uint32_t m_txInFlightLen = 0;
  ILinkTxDoneSource* m_txDone = nullptr;

  uint8_t m_frameBuf[kMaxFrameBytes]{};
  uint32_t m_frameLen = 0;

  uint32_t m_txTimeoutCount = 0;
  uint32_t m_txDroppedCount = 0;
  uint32_t m_sentFrames = 0;
  uint32_t m_consecTxTimeouts = 0;
  uint32_t m_selftestTries = 0;
};

}  // namespace Components
#endif
