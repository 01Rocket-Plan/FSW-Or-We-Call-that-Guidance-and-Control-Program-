// ======================================================================
// \title  BreakwireDriver.cpp
// \author 唐德遠 MCU組
// \brief  UsMcu 每拍（rg1kHz）執行單線開汲極協議，送 DiscreteSample 給 flightMode.discreteIn。
// ======================================================================
#include "Components/MCU/FlightMode/BreakwireDriver/BreakwireDriver.hpp"

namespace Mcu {

BreakwireDriver::BreakwireDriver(const char* compName)
    : BreakwireDriverComponentBase(compName),
      m_hal(&m_defaultHal),
      m_gpio(21),
      m_seq(0),
      m_usLaunchNoGo(false) {}

BreakwireDriver::~BreakwireDriver() {}

void BreakwireDriver::configureGpio(U8 gpio) {
  m_gpio = gpio;
  if (m_hal != nullptr) {
    m_hal->configure(m_gpio);
  }
}

void BreakwireDriver::noGoIn_handler(FwIndexType, bool noGo) {
  m_usLaunchNoGo = noGo;
}

void BreakwireDriver::schedIn_handler(FwIndexType, U32) {
  const Fw::Time now = this->getTime();
  const F64 t_s = static_cast<F64>(now.getSeconds()) + static_cast<F64>(now.getUSeconds()) * 1e-6;
  const bool pinHigh = (m_hal != nullptr) ? m_hal->readPinHigh(m_gpio) : true;
  const UsBwOut out = m_core.tick(pinHigh, m_usLaunchNoGo);
  if (m_hal != nullptr) {
    m_hal->setDriveLow(m_gpio, out.driveLow);
  }
  if (out.handoffJustLatched) {
    this->log_ACTIVITY_HI_UsHandoffLatched();
  }
  if (out.linkLostJustDeclared) {
    this->log_WARNING_HI_UsDsLinkLost();
  }
  if (out.linkSeenJustRestored) {
    this->log_ACTIVITY_HI_UsDsLinkSeen();
  }
  const RocketTypes::SampleHeader hdr(t_s, ++m_seq, true);
  if (this->isConnected_discreteOut_OutputPort(0)) {
    this->discreteOut_out(0, RocketTypes::DiscreteSample(hdr, out.sepSwitchOpen, false));
  }
}

}  // namespace Mcu
