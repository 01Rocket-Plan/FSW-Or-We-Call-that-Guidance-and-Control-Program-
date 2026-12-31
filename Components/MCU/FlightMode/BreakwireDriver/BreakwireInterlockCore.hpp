// ======================================================================
// \title  BreakwireInterlockCore.hpp
// \author 唐德遠 MCU組
// \brief  上下級單線開汲極斷線互鎖協議核心（UsMcu GPIO21 ↔ DsMcu GPIO21 ＋ 兩級共地）。
//         純 C++，不含 F´、不含 ESP-IDF，主機可測。
//
// 協議兩階段（1 kHz，1 拍＝1 ms）：
//   Phase 1（發射台上）：
//     - US（GO）：每 halfPeriodMs（50 ms）交替釋放／拉低（100 ms 週期＝10 Hz 方波）；
//       NO-GO 時停止方波並持續釋放（高阻，外部 10 kΩ 上拉到 3.3 V → HIGH）。
//     - DS：每 dsPulsePeriodMs（50 ms）在線路為 HIGH 時（US 釋放半週期，或 US NO-GO／停擺）
//       拉低 dsPulseWidthMs（5 ms）當作「下級在線」脈衝；DS 自己量測 US 心跳時排除自己的脈衝
//       （脈衝期間＋釋放後 releaseBlankMs 內沿用脈衝前的電位）。
//       連續 confirmHalfPeriods（2）個落在 [minHalfPeriodMs, maxHalfPeriodMs]（30～75 ms）的有效半週期 → GO；
//       逾 hbTimeoutMs（300 ms）無有效半週期 → NO-GO（撤掉 RocketStatus.ready）。DS 不論 US 是否 GO 都持續發脈衝。
//     - US 在自己釋放期間觀察 DS 脈衝：釋放態下 LOW 連續 usPulseMinMs～usPulseMaxMs（2～12 ms）後回到 HIGH
//       → 視為收到 DS 脈衝（連著）。連續 usPulseLossMs（300 ms）沒收到 DS 脈衝 → 判定斷開，
//       回報 sepSwitchOpen=true，交給 FlightMode 既有 20 ms 去彈跳與退回做法。
//       開機後 300 ms 內收到 DS 脈衝 → 連著；開機起 300 ms 沒收到 → 斷開（us_bw_broken_at_boot 路徑）。
//   Phase 2（交接與飛行）：
//     - DS 收到自身 FlightMode 離台後模式（LIFTOFF 及之後飛行態）→ 閂鎖 Phase 2，停止脈衝，
//       持續開汲極拉低（LOW），不再評估上級心跳。
//     - US 在釋放期間連續讀到 LOW 滿 handoffConfirmMs（20 ms）→ 閂鎖 Phase 2（BREAKWIRE），永久釋放輸出，
//       直接回報 pinHigh 給 FlightMode（LOW＝連著、HIGH＝分離扯斷），走既有 20 ms 去彈跳。
//     - 若 US 飛行中重開機（分離前）：開機起手就是釋放，約 20 ms 內看到 DS 持續拉低即直接進 Phase 2。
//     - 若 US 分離後重開機：收不到 DS 脈衝也看不到 DS 拉低，300 ms 後回報斷開 → 退回做法開傘。
// ======================================================================
#ifndef COMPONENTS_MCU_FLIGHTMODE_BREAKWIREDRIVER_BREAKWIREINTERLOCKCORE_HPP
#define COMPONENTS_MCU_FLIGHTMODE_BREAKWIREDRIVER_BREAKWIREINTERLOCKCORE_HPP

#include <cstdint>

#include "Components/MCU/FlightMode/FlightModeCore.hpp"
#include "Components/MCU/Platform/PlatformCore.hpp"

namespace Mcu {

struct BreakwireInterlockParams {
  uint32_t halfPeriodMs = 50;       //!< US Phase 1 GO 方波半週期（50 ms；全週期 100 ms＝10 Hz）
  uint32_t releaseBlankMs = 2;      //!< 釋放開汲極後忽略讀值的上升遮蔽窗（2 ms；RC 上升遠小於此）
  uint32_t handoffConfirmMs = 20;   //!< US 釋放期間連續讀到 LOW 滿此時間 → 閂鎖 Phase 2（20 ms）
  uint32_t minHalfPeriodMs = 30;    //!< DS 有效半週期下限（30 ms；濾除架上 <30 ms 抖動雜訊）
  uint32_t maxHalfPeriodMs = 75;    //!< DS 有效半週期上限（75 ms；50 ms −40%／+50% 容許飄移）
  uint32_t confirmHalfPeriods = 2;  //!< DS 連續幾個有效半週期才從 NO-GO 轉 GO（2＝完整 1 週期 100 ms）
  uint32_t hbTimeoutMs = 300;       //!< DS 心跳逾時（300 ms＝3×100 ms 週期）；逾時未見有效半週期 → NO-GO
  uint32_t dsPulsePeriodMs = 50;    //!< DS Phase 1 在線脈衝週期（50 ms；＝US 半週期，每個 US 釋放半週期約有一次機會）
  uint32_t dsPulseWidthMs = 5;      //!< DS 在線脈衝寬度（5 ms；遠小於 handoffConfirmMs＝20 ms）
  uint32_t usPulseMinMs = 2;        //!< US 認定 DS 脈衝的 LOW 寬度下限（2 ms；濾除 1 ms 抖動）
  uint32_t usPulseMaxMs = 12;       //!< US 認定 DS 脈衝的 LOW 寬度上限（12 ms；5 ms＋取樣／時脈誤差，仍比 20 ms 交接少 8 ms）
  uint32_t usPulseLossMs = 300;     //!< US 連續這麼久沒收到 DS 脈衝 → 判定斷開（300 ms＝6×50 ms 脈衝週期，同 DS 心跳逾時）
};

enum class UsBwPhase : uint8_t {
  PAD_HEARTBEAT = 0,  //!< Phase 1：架上送心跳方波（NO-GO 時釋放）；依 DS 脈衝判斷連著／斷開
  BREAKWIRE = 1,      //!< Phase 2：交接完成，純輸入讀斷線（LOW＝連著、HIGH＝斷開）
};

struct UsBwOut {
  bool driveLow = false;            //!< 開汲極輸出：true＝拉低、false＝釋放（高阻）
  bool sepSwitchOpen = false;       //!< 給 FlightMode.discreteIn（Phase 1：300 ms 沒收到 DS 脈衝 → true）
  UsBwPhase phase = UsBwPhase::PAD_HEARTBEAT;
  bool handoffJustLatched = false;  //!< 本拍剛從 Phase 1 切到 Phase 2（外殼發事件用）
  bool linkLostJustDeclared = false;  //!< 本拍剛判定 300 ms 沒收到 DS 脈衝（外殼發事件用）
  bool linkSeenJustRestored = false;  //!< 本拍判定斷開後又收到 DS 脈衝（外殼發事件用）
};

class UsBreakwireCore {
 public:
  void setParams(const BreakwireInterlockParams& p) { m_p = p; }
  const BreakwireInterlockParams& params() const { return m_p; }

  //! 每拍（1 kHz＝1 ms）呼叫一次。
  //! pinHigh：上一拍驅動設定後讀到的 GPIO21 實際電位（true＝HIGH、false＝LOW）。
  //! usLaunchNoGo：FlightMode 自檢合併結論（usMpuNoGo ∨ usBreakwireNoGo）。
  UsBwOut tick(bool pinHigh, bool usLaunchNoGo);

  UsBwPhase phase() const { return m_phase; }
  bool drivingLow() const { return m_drivingLow; }
  bool linkLost() const { return m_linkLost; }
  uint32_t dsPulseCount() const { return m_dsPulseCount; }
  uint32_t driveLowCount() const { return m_driveLowCount; }

 private:
  BreakwireInterlockParams m_p{};
  UsBwPhase m_phase = UsBwPhase::PAD_HEARTBEAT;
  bool m_drivingLow = false;        //!< 開機起手為釋放（不搶拉低，且利於飛行中重開機直接偵測 DS 拉低）
  uint32_t m_halfTicks = 0;         //!< 目前半週期已過拍數
  uint32_t m_releasedTicks = 0;     //!< 連續處於釋放態的拍數（用於 releaseBlankMs）
  uint32_t m_lowRun = 0;            //!< 釋放態期間連續讀到 LOW 的拍數（含遮蔽期，保留完整脈衝寬度）
  uint32_t m_sinceDsPulseTicks = 0;  //!< 距離上次收到 DS 脈衝的拍數（開機起算）
  bool m_linkLost = false;          //!< Phase 1：連續 usPulseLossMs 沒收到 DS 脈衝
  uint32_t m_dsPulseCount = 0;      //!< 累計收到的 DS 脈衝數（診斷用）
  uint32_t m_driveLowCount = 0;     //!< 累計拉低拍數（診斷／SIL 驗證用）
};

enum class DsBwPhase : uint8_t {
  PAD_MONITOR = 0,      //!< Phase 1：架上發在線脈衝並監看 US 心跳方波
  FLIGHT_HOLD_LOW = 1,  //!< Phase 2：離台後持續拉低，供 US 斷線偵測
};

enum class DsBwEvent : uint8_t {
  NONE = 0,
  US_GO = 1,             //!< 收到有效心跳 → 解除禁止發射
  US_NOGO = 2,           //!< 逾時未收到有效心跳 → 禁止發射
  HANDOFF_HOLD_LOW = 3,  //!< 離台切換為持續拉低
};

struct DsBwOut {
  bool driveLow = false;  //!< 開汲極輸出：Phase 1 只在在線脈衝期間為 true，Phase 2 恆為 true
  bool usGo = false;      //!< 給 UmbilicalLink.usGoIn（fail-safe：開機預設 false）
  DsBwPhase phase = DsBwPhase::PAD_MONITOR;
  DsBwEvent event = DsBwEvent::NONE;
};

class DsBreakwireCore {
 public:
  void setParams(const BreakwireInterlockParams& p) { m_p = p; }
  const BreakwireInterlockParams& params() const { return m_p; }

  //! 判斷下級 FlightMode 是否已進入離台後飛行態（同 FlightModeCore inFlightSet）。
  //! PAD_IDLE／ARMED／HANGFIRE 回傳 false（仍在架上，維持 Phase 1）。
  static bool isFlightMode(FmMode m);

  //! 每拍（1 kHz＝1 ms）呼叫一次。
  //! pinHigh：上一拍驅動設定後讀到的 GPIO21 實際電位。
  DsBwOut tick(bool pinHigh, FmMode dsMode);

  //! 開機時呼叫一次：異常重開（isAbnormalReset）且 NvFlags 已記錄離台 → 直接進 Phase 2（持續拉低、不發脈衝）。
  //! 其他情況維持 Phase 1（開機預設 NO-GO）。回傳是否直接進入 Phase 2。
  bool resumeAfterReboot(ResetCause cause, bool liftoffFlagSet);

  DsBwPhase phase() const { return m_phase; }
  bool usGo() const { return m_usGo; }
  uint32_t validHalfCount() const { return m_validHalfCount; }
  uint32_t totalValidHalves() const { return m_totalValidHalves; }
  uint32_t pulseCount() const { return m_pulseCount; }

 private:
  BreakwireInterlockParams m_p{};
  DsBwPhase m_phase = DsBwPhase::PAD_MONITOR;
  bool m_usGo = false;  //!< fail-safe：未確認心跳前一律 NO-GO
  bool m_haveSample = false;
  bool m_lastLevelHigh = true;
  bool m_nogoAnnounced = false;
  uint32_t m_levelTicks = 0;
  uint32_t m_sinceValidEdgeTicks = 0;
  uint32_t m_validHalfCount = 0;
  uint32_t m_totalValidHalves = 0;
  // 在線脈衝
  uint32_t m_periodTicks = 0;    //!< 距離上次脈衝開始的拍數
  uint32_t m_pulseTicks = 0;     //!< 目前脈衝已拉低拍數
  bool m_pulsing = false;
  bool m_firstPulsePending = true;  //!< 開機後線路第一次為 HIGH 就發第一個脈衝（不必等一個週期）
  bool m_prevPulsing = false;    //!< 上一拍是否在脈衝（本拍讀值反映上一拍的驅動）
  uint32_t m_postPulseBlank = 0; //!< 脈衝釋放後剩餘遮蔽拍數
  bool m_levelBeforePulse = true;
  uint32_t m_pulseCount = 0;
};

}  // namespace Mcu

#endif
