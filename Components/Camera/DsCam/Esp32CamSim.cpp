#include "Components/Camera/DsCam/Esp32CamSim.hpp"

namespace Components {

Esp32CamSim::Esp32CamSim(const char* compName) : Esp32CamSimComponentBase(compName) {
  m_dev.configure(CamModel::XIAO_ESP32S3, CamRole::DS_CAM);
  m_core.configure(CamModel::XIAO_ESP32S3, CamRole::DS_CAM, 3, 20);
  m_core.setSensorProbe(&m_dev);
  m_core.setLink(&m_dev);
  m_core.setSink(this);
}

void Esp32CamSim::configureIdentity(CamModel model, CamRole role) {
  m_dev.configure(model, role);
  m_core.configure(model, role, 3, 20);
}

void Esp32CamSim::loadParams() {
  Fw::ParamValid v;
  const U32 k = this->paramGet_FAULT_RECOVER_K(v);
  const U32 rr = this->paramGet_FAULT_RECOVER_R(v);
  const U8 mode = this->paramGet_FAULT_RECOVER(v);
  if (mode == 0u) {
    m_core.setFaultRecover(false, k, rr);
  } else if (mode == 1u) {
    m_core.setFaultRecover(true, k, rr);
  } else {
    m_core.setFaultRecoverAuto(k, rr);  // 依角色：US_CAM 開、DS_CAM 關
  }
}

void Esp32CamSim::parameterUpdated(FwPrmIdType) { loadParams(); }
void Esp32CamSim::parametersLoaded() { loadParams(); }

void Esp32CamSim::configureSil(bool autoPowerOn, bool autoCapture) {
  m_autoPowerOn = autoPowerOn;
  m_autoCapture = autoCapture;
}

void Esp32CamSim::writeTlm() { this->tlmWrite_Status(m_core.status()); }

void Esp32CamSim::respond(FwOpcodeType opCode, U32 cmdSeq, Esp32CamCmdResult r) {
  const Fw::CmdResponse resp =
      (r == Esp32CamCmdResult::OK) ? Fw::CmdResponse::OK : Fw::CmdResponse::EXECUTION_ERROR;
  this->cmdResponse_out(opCode, cmdSeq, resp);
}

void Esp32CamSim::sched1Hz_handler(FwIndexType, U32) {
  if (m_autoPowerOn && m_core.state() == CamState::OFF) {
    m_autoPowerOn = false;  // 只自動上電一次
    (void)m_core.powerOn();
  }
  m_core.tick1Hz();
  writeTlm();
}

void Esp32CamSim::sched100Hz_handler(FwIndexType, U32) {
  m_dev.advance();
  m_core.tick100Hz();
  if (m_autoCapture && m_core.state() == CamState::READY) {
    m_autoCapture = false;  // 只自動開始一次
    (void)m_core.captureStart();
  }
}

void Esp32CamSim::POWER_ON_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
  respond(opCode, cmdSeq, esp32CamCmdResult(m_core.powerOn()));
}

void Esp32CamSim::RESET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
  respond(opCode, cmdSeq, esp32CamCmdResult(m_core.reset()));
}

void Esp32CamSim::CAPTURE_START_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
  respond(opCode, cmdSeq, esp32CamCmdResult(m_core.captureStart()));
}

void Esp32CamSim::CAPTURE_STOP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
  respond(opCode, cmdSeq, esp32CamCmdResult(m_core.captureStop()));
}

void Esp32CamSim::STOP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
  // 同舊 OV7670 驅動：STOP 一律 OK
  m_core.stop();
  this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
  writeTlm();
}

void Esp32CamSim::SIM_INJECT_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 fault) {
  m_dev.setFault(static_cast<Esp32CamSimFault>(fault));
  this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void Esp32CamSim::SIM_SET_FRAME_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 enable) {
  m_dev.setFramesEnabled(enable != 0);
  this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void Esp32CamSim::onStateChange(CamState from, CamState to) {
  this->log_ACTIVITY_HI_StateChanged(from, to);
  writeTlm();
}

void Esp32CamSim::onFault(CamFault code, uint32_t detail) {
  this->log_WARNING_HI_FaultRaised(code, detail);
  writeTlm();
}

void Esp32CamSim::onSensorDetected(CamSensor sensor, uint16_t pid) {
  this->log_ACTIVITY_HI_CamSensorDetected(sensor, pid);
}

void Esp32CamSim::onRecoverAttempt(uint32_t attempt, uint32_t limit) {
  this->log_ACTIVITY_HI_RecoverAttempt(attempt, limit);
  writeTlm();
}

void Esp32CamSim::onPhotoEmitted(uint32_t photoNumber, uint32_t recFrameRef) {
  this->log_ACTIVITY_HI_PhotoEmitted(photoNumber, recFrameRef);
}

}  // namespace Components
