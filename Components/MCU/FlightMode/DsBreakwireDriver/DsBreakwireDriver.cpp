// ======================================================================
// \title  DsBreakwireDriver.cpp
// \author 唐德遠 MCU組
// \brief  DsMcu 每拍（rg1kHz）監看上級開汲極心跳（Phase 1）或離台後持續拉低（Phase 2）。
// ======================================================================
#include "Components/MCU/FlightMode/DsBreakwireDriver/DsBreakwireDriver.hpp"

namespace Mcu {

DsBreakwireDriver::DsBreakwireDriver(const char* compName)
    : DsBreakwireDriverComponentBase(compName),
      m_hal(&m_defaultHal),
      m_dsMode(FmMode::PAD_IDLE),
      m_gpio(21),
      m_samples(0),
      m_flagWritten(false) {}

DsBreakwireDriver::~DsBreakwireDriver() {}

void DsBreakwireDriver::configureGpio(U8 gpio) {
  m_gpio = gpio;
  if (m_hal != nullptr) {
    m_hal->configure(m_gpio);
  }
}

namespace {
//! NvFlags phase 欄位借用為「下級已離台」紀錄（FlightMode 目前不讀寫 phase）。
constexpr U32 kDsLiftoffPhaseMark = 0x44534C31u;  // 'D','S','L','1'
}  // namespace

void DsBreakwireDriver::configureBoot(ResetCause cause) {
  if (!this->isConnected_phaseGetOut_OutputPort(0)) return;
  const U32 stored = this->phaseGetOut_out(0);
  const bool flagSet = (stored == kDsLiftoffPhaseMark);
  if (!isAbnormalReset(cause)) {
    // 正常上電／軟體重開／未知：清除離台紀錄，下一次飛行重新記錄
    if (flagSet && this->isConnected_phaseSetOut_OutputPort(0)) {
      if (this->phaseSetOut_out(0, 0u) != Fw::Success::SUCCESS) this->log_WARNING_HI_DsLiftoffFlagWriteFail();
    }
    return;
  }
  if (m_core.resumeAfterReboot(cause, flagSet)) {
    m_flagWritten = true;
    if (m_hal != nullptr) m_hal->setDriveLow(m_gpio, true);
    this->log_WARNING_HI_DsBreakwireResumeHoldLow();
  }
}

void DsBreakwireDriver::modeIn_handler(FwIndexType, const RocketTypes::FlightModeId& mode) {
  m_dsMode = static_cast<FmMode>(static_cast<uint8_t>(mode.e));
}

void DsBreakwireDriver::schedIn_handler(FwIndexType, U32) {
  ++m_samples;
  const bool pinHigh = (m_hal != nullptr) ? m_hal->readPinHigh(m_gpio) : true;
  const DsBwOut out = m_core.tick(pinHigh, m_dsMode);
  if (m_hal != nullptr) {
    m_hal->setDriveLow(m_gpio, out.driveLow);
  }
  if (out.phase == DsBwPhase::FLIGHT_HOLD_LOW && !m_flagWritten && this->isConnected_phaseSetOut_OutputPort(0)) {
    // 觀察到自身 FlightMode 進入飛行態（離台）：記錄離台，供異常重開後直接回到 Phase 2
    m_flagWritten = true;
    if (this->phaseSetOut_out(0, kDsLiftoffPhaseMark) != Fw::Success::SUCCESS) {
      m_flagWritten = false;  // 寫入失敗下一拍重試
      this->log_WARNING_HI_DsLiftoffFlagWriteFail();
    }
  }
  if (out.event == DsBwEvent::US_GO) {
    this->log_ACTIVITY_HI_UsInterlockGo();
  } else if (out.event == DsBwEvent::US_NOGO) {
    this->log_WARNING_HI_UsInterlockNoGo();
  } else if (out.event == DsBwEvent::HANDOFF_HOLD_LOW) {
    this->log_ACTIVITY_HI_DsBreakwireHoldLow();
  }
  if (this->isConnected_usGoOut_OutputPort(0)) {
    this->usGoOut_out(0, out.usGo);
  }
}

}  // namespace Mcu
