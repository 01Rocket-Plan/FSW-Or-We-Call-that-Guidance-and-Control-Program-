#include "Components/Servo/SepServoDriver/SepServoDriver.hpp"
#include "Components/Servo/Pwm/ServoPwmPins.hpp"
#include <cstring>

namespace Components {

namespace {
enum DropReason : U8 { DROP_NOT_READY = 1, DROP_SEQ = 2, DROP_INVALID = 3 };
enum FaultReason : U8 { FAULT_SELFTEST = 1, FAULT_MODEL_ROLE = 3 };
// 2×MG92B 左右各一（PINMAP §1、§3）：bit0 = SEP_L，bit1 = SEP_R。
// 兩顆同一拍一起釋放，沒有錯開。FlightMode 仍送 0x07（不改 FlightMode），bit2 在這裡被遮掉。
constexpr U8 kSepChannels = 2;
constexpr U8 kSepBits = 0x03;
}  // namespace

SepServoDriver::SepServoDriver(const char* compName)
    : SepServoDriverComponentBase(compName),
      m_state(RocketTypes::DrvState::OFF),
      m_uv(RocketTypes::UvState::NOMINAL),
      m_lastSeq(0),
      m_haveSeq(false),
      m_activeMask(0),
      m_lockedMask(kSepBits),
      m_tlmDiv(0),
      m_stateEnter_s(0.0),
      m_pwmConfigured(false),
      m_ledcTimerId(ServoPwmPins::SEP_LEDC_TIMER),
      m_gpioN(0),
      m_lock_us(Mg92bLimits::kLockUs),
      m_fire_us(Mg92bLimits::kFireUs),
      m_fireHold_s(0.5f),
      m_min_us(Mg92bLimits::kPulseMinUs),
      m_max_us(Mg92bLimits::kPulseMaxUs),
      m_selftestDeadline_s(1.0f),
      m_model(Components::ServoModel::MG92B),
      m_role(Components::ServoRole::SEP) {
  for (U8 i = 0; i < 4; ++i) {
    m_out_us[i] = Mg92bLimits::kLockUs;  // lock_us default
    m_fireStart_s[i] = 0.0;
  }
  for (U8 i = 0; i < kSepChannels; ++i) {
    m_chCfg[i].gpio = ServoPwmPins::SEP_GPIO[i];
    m_chCfg[i].hwCh = ServoPwmPins::SEP_LEDC_CH[i];
  }
  m_gpioN = kSepChannels;
}

void SepServoDriver::configure(const U8* gpioPins, U8 nPins) {
  m_gpioN = (nPins > kSepChannels) ? kSepChannels : nPins;
  for (U8 i = 0; i < m_gpioN; ++i) {
    m_chCfg[i].gpio = gpioPins[i];
    m_chCfg[i].hwCh = ServoPwmPins::SEP_LEDC_CH[i];
  }
  m_pwmConfigured = false;
}

void SepServoDriver::configure(const PwmOutChannel* ch, U8 n, U8 ledcTimerId) {
  if (ch == nullptr || n == 0) {
    return;
  }
  m_gpioN = (n > kSepChannels) ? kSepChannels : n;
  for (U8 i = 0; i < m_gpioN; ++i) {
    m_chCfg[i] = ch[i];
  }
  m_ledcTimerId = ledcTimerId;
  m_pwmConfigured = false;
}

void SepServoDriver::loadParams() {
  Fw::ParamValid v;
  m_model = this->paramGet_model(v);
  m_role = this->paramGet_role(v);
  m_lock_us = this->paramGet_lock_us(v);
  m_fire_us = this->paramGet_fire_us(v);
  m_fireHold_s = this->paramGet_fire_hold_s(v);
  m_min_us = this->paramGet_pulse_min_us(v);
  m_max_us = this->paramGet_pulse_max_us(v);
  m_selftestDeadline_s = this->paramGet_selftest_deadline_s(v);
}

void SepServoDriver::parameterUpdated(FwPrmIdType) { loadParams(); }
void SepServoDriver::parametersLoaded() { loadParams(); }

F64 SepServoDriver::now_s() const {
  const Fw::Time t = this->getTime();
  return static_cast<F64>(t.getSeconds()) + static_cast<F64>(t.getUSeconds()) * 1e-6;
}

void SepServoDriver::enterState(RocketTypes::DrvState::T st, U8 faultReason) {
  if (m_state == st) {
    return;
  }
  m_state = st;
  m_stateEnter_s = now_s();
  this->tlmWrite_drvState(RocketTypes::DrvState(st));
  if (st == RocketTypes::DrvState::READY) {
    this->log_ACTIVITY_HI_EnterReady();
  } else if (st == RocketTypes::DrvState::FAULT) {
    this->log_WARNING_HI_EnterFault(faultReason);
    // SepFaultHold ONLY on FAULT entry: unreleased stay at lock_us
    const U8 fired = readFiredMask();
    m_lockedMask = static_cast<U8>((~fired) & kSepBits);
    for (U8 i = 0; i < kSepChannels; ++i) {
      if ((m_lockedMask & (1u << i)) != 0) {
        m_out_us[i] = clampUs(m_lock_us);
        m_activeMask = static_cast<U8>(m_activeMask & ~(1u << i));
      }
    }
    this->log_WARNING_HI_SepFaultHold(m_lockedMask);
    applyPwm();
  }
}

void SepServoDriver::ensurePwmConfigured() {
  U8 n = (m_gpioN > 0) ? m_gpioN : kSepChannels;
  if (n > PwmOut::kMaxChannels) {
    n = PwmOut::kMaxChannels;
  }
  (void)m_pwm.configure(ServoPwmPins::kPwmHz, m_ledcTimerId, m_chCfg, n);
}

U16 SepServoDriver::clampUs(U16 raw) const {
  // Model hard limits from Mg92bCore, then optional tighter param window.
  bool modelClamped = false;
  U16 used = m_mg92b.clampPulseUs(raw, modelClamped);
  (void)modelClamped;
  if (used < m_min_us) {
    return m_min_us;
  }
  if (used > m_max_us) {
    return m_max_us;
  }
  return used;
}

bool SepServoDriver::modelRoleOk() const {
  return m_model == Components::ServoModel::MG92B && m_role == Components::ServoRole::SEP;
}

U8 SepServoDriver::readFiredMask() {
  U8 mask = 0;
  if (this->isConnected_sepReleasedGet_OutputPort(0)) {
    mask = this->sepReleasedGet_out(0);
  }
  return static_cast<U8>(mask & kSepBits);
}

bool SepServoDriver::tryFireChannel(U8 ch) {
  const U8 bit = static_cast<U8>(1u << ch);
  const U8 fired = readFiredMask();
  if ((fired & bit) != 0) {
    this->log_WARNING_LO_SepAlreadyFired(ch);
    return false;
  }
  if (!this->isConnected_sepReleasedSet_OutputPort(0)) {
    // No NvFlags connected: refuse fire (cannot guarantee once-only)
    this->log_WARNING_HI_SepNvWriteFail(ch);
    m_out_us[ch] = clampUs(m_lock_us);
    return false;
  }
  const Fw::Success st = this->sepReleasedSet_out(0, bit);
  if (st != Fw::Success::SUCCESS) {
    // Do NOT enter FAULT; keep lock_us; later cmd may retry
    this->log_WARNING_HI_SepNvWriteFail(ch);
    m_out_us[ch] = clampUs(m_lock_us);
    return false;
  }
  m_out_us[ch] = clampUs(m_fire_us);
  m_activeMask = static_cast<U8>(m_activeMask | bit);
  m_lockedMask = static_cast<U8>(m_lockedMask & ~bit);
  m_fireStart_s[ch] = now_s();
  this->log_ACTIVITY_HI_SepFire(ch);
  return true;
}

void SepServoDriver::emitPwmOut() {
  if (!this->isConnected_pwmOut_OutputPort(0)) {
    return;
  }
  const U8 mask = static_cast<U8>(m_activeMask | readFiredMask());
  this->pwmOut_out(0, RocketTypes::SepCmd(now_s(), m_lastSeq, mask, true));
}

void SepServoDriver::applyPwm() {
  m_pwm.setPulses_us(m_out_us, kSepChannels);
  emitPwmOut();
}

void SepServoDriver::writeTlm() {
  this->tlmWrite_drvState(RocketTypes::DrvState(m_state));
  this->tlmWrite_lastSeq(m_lastSeq);
  this->tlmWrite_firedMask(readFiredMask());
  this->tlmWrite_lockedMask(m_lockedMask);
  this->tlmWrite_uvState(m_uv);
  this->tlmWrite_model(m_model);
  this->tlmWrite_role(m_role);
}

void SepServoDriver::uvIn_handler(FwIndexType, const RocketTypes::UvState& st) {
  const bool changed = (st.e != m_uv.e);
  m_uv = st;
  if (changed) {  // 同一級重複送來不記（#38）
    this->tlmWrite_uvState(st);
    this->log_ACTIVITY_HI_UvSeen(st);
  }
}

void SepServoDriver::logDrop(U32 seq, U8 reason) {
  if (!m_dropLogged || reason != m_lastDropReason) {  // 同原因連續只記第一筆；原因改變或收到有效指令後重新記（#38）
    m_dropLogged = true;
    m_lastDropReason = reason;
    this->log_WARNING_LO_CmdDropped(seq, reason);
  }
}

void SepServoDriver::cmdIn_handler(FwIndexType, const RocketTypes::SepCmd& c) {
  if (m_state != RocketTypes::DrvState::READY) {
    logDrop(c.get_seq(), DROP_NOT_READY);
    return;
  }
  if (!c.get_valid()) {
    logDrop(c.get_seq(), DROP_INVALID);
    return;
  }
  if (m_haveSeq && c.get_seq() <= m_lastSeq) {
    logDrop(c.get_seq(), DROP_SEQ);
    return;
  }
  m_dropLogged = false;
  m_haveSeq = true;
  m_lastSeq = c.get_seq();

  const U8 req = static_cast<U8>(c.get_channelMask() & kSepBits);
  for (U8 i = 0; i < kSepChannels; ++i) {
    if ((req & (1u << i)) != 0) {
      (void)tryFireChannel(i);
    }
  }
  applyPwm();
}

void SepServoDriver::schedIn_handler(FwIndexType, U32) {
  const F64 t = now_s();

  switch (m_state) {
    case RocketTypes::DrvState::OFF:
      enterState(RocketTypes::DrvState::INIT);
      break;
    case RocketTypes::DrvState::INIT:
      ensurePwmConfigured();
      m_pwmConfigured = m_pwm.init();
      for (U8 i = 0; i < kSepChannels; ++i) {
        m_out_us[i] = clampUs(m_lock_us);
      }
      enterState(RocketTypes::DrvState::SELFTEST);
      break;
    case RocketTypes::DrvState::SELFTEST:
      if (!modelRoleOk()) {
        this->log_WARNING_HI_ModelRoleMismatch(m_model, m_role);
        enterState(RocketTypes::DrvState::FAULT, FAULT_MODEL_ROLE);
      } else if (m_pwmConfigured && m_pwm.ready() && m_min_us < m_max_us) {
        // Seed lockedMask from NV (already-fired stay released state)
        const U8 fired = readFiredMask();
        m_lockedMask = static_cast<U8>((~fired) & kSepBits);
        applyPwm();
        this->tlmWrite_model(m_model);
        this->tlmWrite_role(m_role);
        enterState(RocketTypes::DrvState::READY);
      } else if ((t - m_stateEnter_s) >= static_cast<F64>(m_selftestDeadline_s)) {
        enterState(RocketTypes::DrvState::FAULT, FAULT_SELFTEST);
      }
      break;
    case RocketTypes::DrvState::READY:
      // After fire_hold_s, leave hardware at last fire pulse (no re-fire); do not return to lock
      for (U8 i = 0; i < kSepChannels; ++i) {
        const U8 bit = static_cast<U8>(1u << i);
        if ((m_activeMask & bit) != 0) {
          if ((t - m_fireStart_s[i]) >= static_cast<F64>(m_fireHold_s)) {
            m_activeMask = static_cast<U8>(m_activeMask & ~bit);
            // keep m_out_us[i] at fire_us (released channel keeps state)
          }
        }
      }
      break;
    case RocketTypes::DrvState::FAULT:
    default:
      break;
  }

  if (++m_tlmDiv >= 1000) {
    m_tlmDiv = 0;
    writeTlm();
  }
}

}  // namespace Components
