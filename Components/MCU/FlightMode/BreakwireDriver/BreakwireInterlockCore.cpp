// ======================================================================
// \title  BreakwireInterlockCore.cpp
// \author 唐德遠 MCU組
// \brief  上下級單線開汲極斷線互鎖協議核心實作（1 kHz，1 拍＝1 ms）。
// ======================================================================
#include "Components/MCU/FlightMode/BreakwireDriver/BreakwireInterlockCore.hpp"

namespace Mcu {

namespace {
constexpr uint32_t kSatMax = 0xFFFFFFFFu;
inline void satInc(uint32_t& v) {
  if (v < kSatMax) ++v;
}
}  // namespace

UsBwOut UsBreakwireCore::tick(bool pinHigh, bool usLaunchNoGo) {
  UsBwOut out{};

  // Phase 2（BREAKWIRE）：單向閂鎖，永久釋放輸出，直接回報 pinHigh（LOW＝連著、HIGH＝斷開）
  if (m_phase == UsBwPhase::BREAKWIRE) {
    m_drivingLow = false;
    out.driveLow = false;
    out.sepSwitchOpen = pinHigh;
    out.phase = UsBwPhase::BREAKWIRE;
    return out;
  }

  // Phase 1：只在上一拍為釋放態時觀察線路（自己拉低時讀到的 LOW 沒有意義）
  if (!m_drivingLow) {
    satInc(m_releasedTicks);
    if (!pinHigh) {
      satInc(m_lowRun);
      if (m_lowRun >= m_p.handoffConfirmMs) {
        // DS 離台後持續拉低 → 交接進 Phase 2（5～12 ms 的 DS 脈衝不會到這裡）
        m_phase = UsBwPhase::BREAKWIRE;
        m_drivingLow = false;
        out.driveLow = false;
        out.sepSwitchOpen = false;  // 剛看到 DS 持續拉低，本拍連著
        out.phase = UsBwPhase::BREAKWIRE;
        out.handoffJustLatched = true;
        return out;
      }
    } else {
      // LOW 結束回到 HIGH：寬度落在脈衝範圍且已過上升遮蔽 → 收到 DS 在線脈衝
      if (m_lowRun >= m_p.usPulseMinMs && m_lowRun <= m_p.usPulseMaxMs && m_releasedTicks > m_p.releaseBlankMs) {
        m_sinceDsPulseTicks = 0;
        satInc(m_dsPulseCount);
        if (m_linkLost) {
          m_linkLost = false;
          out.linkSeenJustRestored = true;
        }
      }
      m_lowRun = 0;
    }
  } else {
    // 自己拉低：釋放期間未結束的 LOW 不算脈衝
    m_releasedTicks = 0;
    m_lowRun = 0;
  }

  satInc(m_sinceDsPulseTicks);
  if (!m_linkLost && m_sinceDsPulseTicks >= m_p.usPulseLossMs) {
    m_linkLost = true;
    out.linkLostJustDeclared = true;
  }

  // 決定本拍開汲極輸出
  if (usLaunchNoGo) {
    // NO-GO：立刻停止心跳方波並釋放（高阻 → 外部上拉 HIGH）
    if (m_drivingLow) {
      m_drivingLow = false;
      m_releasedTicks = 0;
      m_lowRun = 0;
    }
    m_halfTicks = 0;
  } else {
    satInc(m_halfTicks);
    const uint32_t half = (m_p.halfPeriodMs > 0) ? m_p.halfPeriodMs : 1u;
    if (m_halfTicks >= half) {
      m_halfTicks = 0;
      m_drivingLow = !m_drivingLow;
      if (!m_drivingLow) {
        m_releasedTicks = 0;
        m_lowRun = 0;
      }
    }
  }

  if (m_drivingLow) satInc(m_driveLowCount);
  out.driveLow = m_drivingLow;
  out.sepSwitchOpen = m_linkLost;  // 300 ms 沒收到 DS 脈衝 → 斷開，交給 FlightMode 既有去彈跳／退回做法
  out.phase = UsBwPhase::PAD_HEARTBEAT;
  return out;
}

bool DsBreakwireCore::isFlightMode(FmMode m) {
  switch (m) {
    case FmMode::LIFTOFF:
    case FmMode::BOOST_PASSIVE:
    case FmMode::BOOST_ACTIVE:
    case FmMode::COAST:
    case FmMode::SEPARATED:
    case FmMode::LS_DESCENT:
    case FmMode::LS_CHUTE:
    case FmMode::LS_LANDED:
    case FmMode::ABORT:
    case FmMode::SEP_FAIL:
      return true;
    default:
      return false;
  }
}

bool DsBreakwireCore::resumeAfterReboot(ResetCause cause, bool liftoffFlagSet) {
  if (m_phase != DsBwPhase::PAD_MONITOR) return false;
  if (!isAbnormalReset(cause) || !liftoffFlagSet) return false;
  m_phase = DsBwPhase::FLIGHT_HOLD_LOW;
  m_usGo = false;
  m_pulsing = false;
  return true;
}

DsBwOut DsBreakwireCore::tick(bool pinHigh, FmMode dsMode) {
  DsBwOut out{};

  // Phase 2（FLIGHT_HOLD_LOW）：已離台，持續拉低供上級斷線偵測，不再評估上級狀態
  if (m_phase == DsBwPhase::FLIGHT_HOLD_LOW) {
    out.driveLow = true;
    out.usGo = false;
    out.phase = DsBwPhase::FLIGHT_HOLD_LOW;
    return out;
  }

  // 交接依據：下級自身 FlightMode 離台觸發成立（進入飛行態）
  if (isFlightMode(dsMode)) {
    m_phase = DsBwPhase::FLIGHT_HOLD_LOW;
    m_usGo = false;
    m_pulsing = false;
    out.driveLow = true;
    out.usGo = false;
    out.phase = DsBwPhase::FLIGHT_HOLD_LOW;
    out.event = DsBwEvent::HANDOFF_HOLD_LOW;
    return out;
  }

  out.phase = DsBwPhase::PAD_MONITOR;

  // 1) 心跳量測用的「邏輯電位」：排除 DS 自己的脈衝（脈衝期間與釋放後遮蔽期沿用脈衝前電位）
  bool levelHigh = pinHigh;
  if (m_prevPulsing) {
    levelHigh = m_levelBeforePulse;
  } else if (m_postPulseBlank > 0) {
    levelHigh = m_levelBeforePulse;
    --m_postPulseBlank;
  }

  if (!m_haveSample) {
    m_haveSample = true;
    m_lastLevelHigh = levelHigh;
    m_levelTicks = 1;
    m_sinceValidEdgeTicks = 1;
  } else {
    satInc(m_sinceValidEdgeTicks);
    if (levelHigh == m_lastLevelHigh) {
      satInc(m_levelTicks);
    } else {
      const uint32_t dur = m_levelTicks;
      m_lastLevelHigh = levelHigh;
      m_levelTicks = 1;
      if (dur >= m_p.minHalfPeriodMs && dur <= m_p.maxHalfPeriodMs) {
        satInc(m_validHalfCount);
        satInc(m_totalValidHalves);
        m_sinceValidEdgeTicks = 0;
        if (!m_usGo && m_validHalfCount >= m_p.confirmHalfPeriods) {
          m_usGo = true;
          m_nogoAnnounced = false;
          out.event = DsBwEvent::US_GO;
        }
      } else {
        m_validHalfCount = 0;
      }
    }
  }

  if (m_sinceValidEdgeTicks >= m_p.hbTimeoutMs) {
    m_validHalfCount = 0;
    if (m_usGo) {
      m_usGo = false;
      m_nogoAnnounced = true;
      out.event = DsBwEvent::US_NOGO;
    } else if (!m_nogoAnnounced) {
      m_nogoAnnounced = true;
      out.event = DsBwEvent::US_NOGO;
    }
  }

  // 2) 在線脈衝：每 dsPulsePeriodMs 一次；到期時若線路為 LOW（US 正在拉低）就等線路回到 HIGH 再發。
  //    不論 US 是否 GO 都持續發脈衝。
  satInc(m_periodTicks);
  if (m_pulsing) {
    satInc(m_pulseTicks);
    if (m_pulseTicks >= m_p.dsPulseWidthMs) {
      m_pulsing = false;
      m_postPulseBlank = m_p.releaseBlankMs;
    }
  } else if ((m_firstPulsePending || m_periodTicks >= m_p.dsPulsePeriodMs) && pinHigh && m_postPulseBlank == 0) {
    m_firstPulsePending = false;
    m_pulsing = true;
    m_pulseTicks = 0;
    m_periodTicks = 0;
    m_levelBeforePulse = levelHigh;
    satInc(m_pulseCount);
  }

  m_prevPulsing = m_pulsing;
  out.driveLow = m_pulsing;
  out.usGo = m_usGo;
  return out;
}

}  // namespace Mcu
