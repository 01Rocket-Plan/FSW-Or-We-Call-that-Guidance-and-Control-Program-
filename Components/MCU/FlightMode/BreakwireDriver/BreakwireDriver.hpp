// ======================================================================
// \title  BreakwireDriver.hpp
// \author 唐德遠 MCU組
// \brief  上級分離斷線偵測 F´ 被動元件。Base ID 0x1480。
//         ESP32 讀 usBreakwireGpio（預設 GPIO21）；SIL 用 SimBreakwireHal（預設連著）。
// ======================================================================
#ifndef COMPONENTS_MCU_FLIGHTMODE_BREAKWIREDRIVER_BREAKWIREDRIVER_HPP
#define COMPONENTS_MCU_FLIGHTMODE_BREAKWIREDRIVER_BREAKWIREDRIVER_HPP

#include "Components/MCU/FlightMode/BreakwireDriver/BreakwireDriverComponentAc.hpp"
#include "Components/MCU/FlightMode/BreakwireDriver/BreakwireHal.hpp"

namespace Mcu {

class BreakwireDriver final : public BreakwireDriverComponentBase {
 public:
  explicit BreakwireDriver(const char* compName);
  ~BreakwireDriver() override;

  //! 拓樸設定階段呼叫（loadParameters 之後，傳入 flightMode.usBreakwireGpio()）
  void configureGpio(U8 gpio);

  //! 拓樸或測試替換 HAL；不呼叫時 ESP_PLATFORM 用 Esp32BreakwireHal、SIL 用 SimBreakwireHal
  void setHal(IBreakwireHal& hal) { m_hal = &hal; }

#if !defined(ESP_PLATFORM)
  SimBreakwireHal& simHal() { return m_defaultHal; }
#endif

  U8 gpio() const { return m_gpio; }
  U32 sampleCount() const { return m_seq; }

 private:
  void schedIn_handler(FwIndexType portNum, U32 context) override;

#if defined(ESP_PLATFORM)
  Esp32BreakwireHal m_defaultHal;
#else
  SimBreakwireHal m_defaultHal;
#endif
  IBreakwireHal* m_hal;
  U8 m_gpio;
  U32 m_seq;
};

}  // namespace Mcu

#endif
