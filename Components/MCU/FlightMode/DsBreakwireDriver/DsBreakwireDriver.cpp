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
      m_samples(0) {}

DsBreakwireDriver::~DsBreakwireDriver() {}

void DsBreakwireDriver::configureGpio(U8 gpio) {
  m_gpio = gpio;
  if (m_hal != nullptr) {
    m_hal->configure(m_gpio);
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
