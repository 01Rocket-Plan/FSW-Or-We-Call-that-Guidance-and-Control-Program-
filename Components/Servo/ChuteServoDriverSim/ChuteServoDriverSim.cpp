#include "Components/Servo/ChuteServoDriverSim/ChuteServoDriverSim.hpp"

namespace Components {

ChuteServoDriverSim::ChuteServoDriverSim(const char* compName)
    : ChuteServoDriverSimComponentBase(compName),
      m_core(ChuteServo::ChuteParams(), *this, *this),
      m_model(Components::ServoModel::SG90),
      m_role(Components::ServoRole::CHUTE) {}

void ChuteServoDriverSim::parametersLoaded() {
  Fw::ParamValid v;
  ChuteServo::ChuteParams p;
  m_model = this->paramGet_model(v);
  m_role = this->paramGet_role(v);
  p.model = static_cast<ChuteServo::ServoModel>(static_cast<U8>(m_model.e));
  p.role = static_cast<ChuteServo::ServoRole>(static_cast<U8>(m_role.e));
  p.closed_us = this->paramGet_closed_us(v);
  p.open_us = this->paramGet_open_us(v);
  p.pulse_min_us = this->paramGet_pulse_min_us(v);
  p.pulse_max_us = this->paramGet_pulse_max_us(v);
  p.selftest_deadline_s = this->paramGet_selftest_deadline_s(v);
  p.tick_hz = 1000.0f;  // rg1kHz
  m_core.configure(p);
}

void ChuteServoDriverSim::schedIn_handler(FwIndexType, U32) {
  if (!m_started) {
    m_core.start();
    m_started = true;
  }
  m_core.tick();
  if (++m_pwmDiv >= 20) {  // 1 kHz → 50 Hz PWM period
    m_pwmDiv = 0;
    m_dev.tick(0.02f);
  }
  this->tlmWrite_drvState(static_cast<RocketTypes::DrvState::T>(m_core.drvState()));
  if (++m_tlmDiv >= 1000) {
    m_tlmDiv = 0;
    this->tlmWrite_lastSeq(m_core.lastSeq());
    this->tlmWrite_deployed(m_core.deployed());
    this->tlmWrite_pulse_us(m_core.pulse_us());
    this->tlmWrite_uvState(static_cast<RocketTypes::UvState::T>(m_core.uvState()));
    this->tlmWrite_model(m_model);
    this->tlmWrite_role(m_role);
    this->tlmWrite_dropCount(m_core.dropCount());
  }
}

void ChuteServoDriverSim::cmdIn_handler(FwIndexType, const RocketTypes::ChuteCmd& c) {
  ChuteServo::ChuteCmd k;
  k.t_s = c.get_t_s();
  k.seq = c.get_seq();
  k.stage = static_cast<uint8_t>(c.get_stage());
  k.side = c.get_side();
  k.valid = c.get_valid();
  const bool was = m_core.deployed();
  m_core.cmdIn(k);
  if (!was && m_core.deployed()) {
    this->tlmWrite_deployed(true);
    this->tlmWrite_pulse_us(m_core.pulse_us());
    this->tlmWrite_lastSeq(m_core.lastSeq());
  }
}

void ChuteServoDriverSim::uvIn_handler(FwIndexType, const RocketTypes::UvState& st) {
  m_core.uvIn(static_cast<ChuteServo::UvState>(st.e));
}

void ChuteServoDriverSim::pwmOut(uint16_t used_us) { m_dev.setCommandPulseUs(0, used_us); }

void ChuteServoDriverSim::evEnterReady() { this->log_ACTIVITY_HI_EnterReady(); }
void ChuteServoDriverSim::evEnterFault(ChuteServo::FaultReason r) { this->log_WARNING_HI_EnterFault(static_cast<U8>(r)); }
void ChuteServoDriverSim::evCmdDropped(uint32_t seq, ChuteServo::DropReason r) {
  this->log_WARNING_LO_CmdDropped(seq, static_cast<U8>(r));
}
void ChuteServoDriverSim::evChuteDeployed(uint16_t open_us) { this->log_ACTIVITY_HI_ChuteDeployed(open_us); }
void ChuteServoDriverSim::evChuteAlreadyDeployed() { this->log_WARNING_LO_ChuteAlreadyDeployed(); }
void ChuteServoDriverSim::evUvSeen(ChuteServo::UvState st) {
  this->tlmWrite_uvState(static_cast<RocketTypes::UvState::T>(st));
  this->log_ACTIVITY_HI_UvSeen(static_cast<RocketTypes::UvState::T>(st));
}
void ChuteServoDriverSim::evModelRoleMismatch(ChuteServo::ServoModel model, ChuteServo::ServoRole role) {
  this->log_WARNING_HI_ModelRoleMismatch(static_cast<Components::ServoModel::T>(model),
                                         static_cast<Components::ServoRole::T>(role));
}

}  // namespace Components
