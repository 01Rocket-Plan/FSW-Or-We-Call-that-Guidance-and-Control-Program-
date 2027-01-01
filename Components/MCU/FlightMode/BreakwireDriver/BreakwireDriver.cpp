// ======================================================================
// \title  BreakwireDriver.cpp
// \author 唐德遠 MCU組
// \brief  每拍（rg1kHz）讀斷線狀態，送 RocketTypes::DiscreteSample 到 flightMode.discreteIn。
// ======================================================================
#include "Components/MCU/FlightMode/BreakwireDriver/BreakwireDriver.hpp"

namespace Mcu {

BreakwireDriver::BreakwireDriver(const char* compName)
    : BreakwireDriverComponentBase(compName), m_hal(&m_defaultHal), m_gpio(21), m_seq(0) {}

BreakwireDriver::~BreakwireDriver() {}

void BreakwireDriver::configureGpio(U8 gpio) {
  m_gpio = gpio;
  if (m_hal != nullptr) {
    m_hal->configure(m_gpio);
  }
}

void BreakwireDriver::schedIn_handler(FwIndexType, U32) {
  const Fw::Time now = this->getTime();
  const F64 t_s = static_cast<F64>(now.getSeconds()) + static_cast<F64>(now.getUSeconds()) * 1e-6;
  const bool sepOpen = (m_hal != nullptr) ? m_hal->readBroken(m_gpio) : false;
  const RocketTypes::SampleHeader hdr(t_s, ++m_seq, true);
  if (this->isConnected_discreteOut_OutputPort(0)) {
    this->discreteOut_out(0, RocketTypes::DiscreteSample(hdr, sepOpen, false));
  }
}

}  // namespace Mcu
