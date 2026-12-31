#include "Components/Servo/ChuteCore/ChuteCore.hpp"

namespace ChuteServo {

uint16_t ChuteCore::clampUs(uint16_t v) const {
  return v < m_p.pulse_min_us ? m_p.pulse_min_us : (v > m_p.pulse_max_us ? m_p.pulse_max_us : v);
}

bool ChuteCore::paramsOk() const {
  return m_p.pulse_min_us < m_p.pulse_max_us && m_p.closed_us != m_p.open_us &&
         m_p.closed_us >= m_p.pulse_min_us && m_p.closed_us <= m_p.pulse_max_us &&
         m_p.open_us >= m_p.pulse_min_us && m_p.open_us <= m_p.pulse_max_us;
}

void ChuteCore::enter(DrvState s) {
  m_state = s;
  m_stateTicks = 0;
}

void ChuteCore::start() {
  if (m_state != DrvState::OFF) return;
  m_pulse = clampUs(m_p.closed_us);
  enter(DrvState::INIT);
}

void ChuteCore::tick() {
  m_stateTicks++;
  switch (m_state) {
    case DrvState::OFF:
      return;
    case DrvState::INIT:
      enter(DrvState::SELFTEST);
      break;
    case DrvState::SELFTEST: {
      if (!(m_p.model == ServoModel::SG90 && m_p.role == ServoRole::CHUTE)) {
        m_sink.evModelRoleMismatch(m_p.model, m_p.role);
        enter(DrvState::FAULT);
        m_sink.evEnterFault(FaultReason::MODEL_ROLE_MISMATCH);
        break;
      }
      bool fail = false;
      const bool done = m_hw.selfTestDone(fail);
      if (fail || (done && !paramsOk())) {
        enter(DrvState::FAULT);
        m_sink.evEnterFault(FaultReason::SELFTEST_FAIL);
      } else if (done) {
        m_pulse = m_deployed ? clampUs(m_p.open_us) : clampUs(m_p.closed_us);
        enter(DrvState::READY);
        m_sink.evEnterReady();
      } else if (static_cast<float>(m_stateTicks) / m_p.tick_hz >= m_p.selftest_deadline_s) {
        enter(DrvState::FAULT);
        m_sink.evEnterFault(FaultReason::SELFTEST_TIMEOUT);
      }
      break;
    }
    case DrvState::READY:
    case DrvState::FAULT:
    default:
      break;  // 保持目前脈寬：關閉或已開
  }
  if (m_state != DrvState::OFF && m_state != DrvState::INIT) m_sink.pwmOut(m_pulse);
}

void ChuteCore::drop(uint32_t seq, DropReason r) {
  m_drop++;
  if (!m_dropLogged || r != m_lastDrop) {
    m_dropLogged = true;
    m_lastDrop = r;
    m_sink.evCmdDropped(seq, r);
  }
}

void ChuteCore::cmdIn(const ChuteCmd& c) {
  if (m_state == DrvState::FAULT) { drop(c.seq, DropReason::FAULT_HOLD); return; }
  if (m_state != DrvState::READY) { drop(c.seq, DropReason::NOT_READY); return; }
  if (!c.valid) { drop(c.seq, DropReason::INVALID); return; }
  if (c.stage != kStageUs) { drop(c.seq, DropReason::WRONG_STAGE); return; }
  if (m_haveSeq && c.seq <= m_lastSeq) { drop(c.seq, DropReason::SEQ); return; }
  m_dropLogged = false;
  m_haveSeq = true;
  m_lastSeq = c.seq;
  if (m_deployed) {
    if (!m_alreadyLogged) {
      m_alreadyLogged = true;
      m_sink.evChuteAlreadyDeployed();
    }
    return;  // 只開一次
  }
  m_deployed = true;
  m_pulse = clampUs(m_p.open_us);
  m_sink.evChuteDeployed(m_pulse);
  m_sink.pwmOut(m_pulse);
}

void ChuteCore::uvIn(UvState st) {
  const bool changed = (st != m_uv);
  m_uv = st;
  if (changed) m_sink.evUvSeen(st);  // 欠壓不擋開傘（傘通道永不卸載）；只記錄
}

}  // namespace ChuteServo
