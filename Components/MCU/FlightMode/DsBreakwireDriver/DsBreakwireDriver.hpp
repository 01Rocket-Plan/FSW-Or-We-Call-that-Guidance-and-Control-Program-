// ======================================================================
// \title  DsBreakwireDriver.hpp
// \author 唐德遠 MCU組
// \brief  下級單線開汲極斷線互鎖 F´ 被動元件（DsMcu）。Base ID 0x1480。
//         邏輯在 DsBreakwireCore；ESP32 讀寫 dsBreakwireGpio（預設 GPIO21）。
// ======================================================================
#ifndef COMPONENTS_MCU_FLIGHTMODE_DSBREAKWIREDRIVER_DSBREAKWIREDRIVER_HPP
#define COMPONENTS_MCU_FLIGHTMODE_DSBREAKWIREDRIVER_DSBREAKWIREDRIVER_HPP

#include "Components/MCU/FlightMode/BreakwireDriver/BreakwireHal.hpp"
#include "Components/MCU/FlightMode/BreakwireDriver/BreakwireInterlockCore.hpp"
#include "Components/MCU/FlightMode/DsBreakwireDriver/DsBreakwireDriverComponentAc.hpp"
#include "Components/MCU/Platform/PlatformCore.hpp"

namespace Mcu {

class DsBreakwireDriver final : public DsBreakwireDriverComponentBase {
 public:
  explicit DsBreakwireDriver(const char* compName);
  ~DsBreakwireDriver() override;

  //! 拓樸設定階段呼叫（loadParameters 之後，傳入 flightMode.dsBreakwireGpio()）
  void configureGpio(U8 gpio);

  //! 拓樸設定階段呼叫（nvFlags.configure 之後）：依重開原因與 NvFlags 離台紀錄決定是否直接進 Phase 2。
  //! 非異常重開（正常上電／軟體重開／未知）時清除離台紀錄。
  void configureBoot(ResetCause cause);

  //! 拓樸或測試替換 HAL；不呼叫時 ESP_PLATFORM 用 Esp32BreakwireHal、SIL 用 SimDsBreakwireHal
  void setHal(IBreakwireHal& hal) { m_hal = &hal; }

#if !defined(ESP_PLATFORM)
  SimDsBreakwireHal& simHal() { return m_defaultHal; }
#endif

  U8 gpio() const { return m_gpio; }
  U32 sampleCount() const { return m_samples; }
  bool usGo() const { return m_core.usGo(); }
  DsBwPhase phase() const { return m_core.phase(); }
  U32 totalValidHalves() const { return m_core.totalValidHalves(); }
  bool liftoffFlagWritten() const { return m_flagWritten; }

 private:
  void schedIn_handler(FwIndexType portNum, U32 context) override;
  void modeIn_handler(FwIndexType portNum, const RocketTypes::FlightModeId& mode) override;

#if defined(ESP_PLATFORM)
  Esp32BreakwireHal m_defaultHal;
#else
  SimDsBreakwireHal m_defaultHal;
#endif
  IBreakwireHal* m_hal;
  DsBreakwireCore m_core;
  FmMode m_dsMode;
  U8 m_gpio;
  U32 m_samples;
  bool m_flagWritten;
};

}  // namespace Mcu

#endif
