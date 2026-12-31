// ======================================================================
// \title  FlightMode.hpp
// \author 殼：MCU 組（EdwardWang+Claude）｜邏輯：FlightModeCore（照 SSS，Edward 2026-11-14 授權）
// \brief  F´ 外殼；邏輯在 FlightModeCore。Base ID 0x1400。
// ======================================================================
#ifndef COMPONENTS_MCU_FLIGHTMODE_FLIGHTMODE_HPP
#define COMPONENTS_MCU_FLIGHTMODE_FLIGHTMODE_HPP

#include "Components/MCU/FlightMode/FlightModeComponentAc.hpp"
#include "Components/MCU/FlightMode/FlightModeCore.hpp"

namespace Mcu {

class FlightMode final : public FlightModeComponentBase {
 public:
  explicit FlightMode(const char* compName);
  ~FlightMode() override;

  //! 拓樸設定階段呼叫（DsMcu → DS、UsMcu → US）。prmDb 裡有 role 時以 prmDb 為準。
  void setDeploymentRole(FmRole role);

  //! [FM-20] 拓樸設定階段呼叫：上次重開原因（← platform.resetCause()）。第一拍前決定要不要走重啟恢復。
  void setResetCause(ResetCause cause) { m_resetCause = cause; }
  //! [FM-20] 拓樸設定階段呼叫：管線端的恢復動作（Controller／ActuatorMgr／Estimator）。可不設（UsMcu）。
  void setRecoveryHooks(IRecoveryHooks* hooks) { m_hooks = hooks; }
  //! [FM-20] 可呼叫的恢復入口（不看重開原因直接做；給 SSS「MCU 當機／醒來」之類路徑之後用）。
  //! 管線清空後重算，FlightMode 狀態不動。要在 rg1kHz 鏈同一個執行緒呼叫（或速率群組停著時）。
  void recover(ResetCause cause);

  //! [FM-18b] 上級斷線偵測 GPIO 腳位（由 FPP 參數 usBreakwireGpio 載入，預設 21；拓樸傳給 BreakwireDriver）。
  U8 usBreakwireGpio() const { return m_usBreakwireGpio; }

  //! [FM-18c] 下級斷線互鎖 GPIO 腳位（由 FPP 參數 dsBreakwireGpio 載入，預設 21；拓樸傳給 DsBreakwireDriver）。
  U8 dsBreakwireGpio() const { return m_dsBreakwireGpio; }

  //! [FM-IN-2／3] discreteIn 收到的有效樣本計數（SIL／驗證用）。
  U32 discreteCount() const { return m_discreteCount; }

 private:
  void applyRole(FmRole role);
  void schedIn_handler(FwIndexType portNum, U32 context) override;
  void stateIn_handler(FwIndexType portNum, const RocketTypes::StateOut& s) override;
  void uvIn_handler(FwIndexType portNum, const RocketTypes::UvState& st) override;
  void discreteIn_handler(FwIndexType portNum, const RocketTypes::DiscreteSample& s) override;
  void padStatusIn_handler(FwIndexType portNum, const Components::PadState& padState, F32 countdown_s, U8 flags,
                           bool linkOk) override;
  void mpuIn_handler(FwIndexType portNum, const RocketTypes::Mpu6050Sample& s) override;
  void parameterUpdated(FwPrmIdType id) override;
  void parametersLoaded() override;

  void loadParams();
  F64 nowSeconds();
  void emitOutputs(const FmOutputs& o);
  void bootCheck();
  void doRecovery(ResetCause cause, bool force);

  FlightModeCore m_core;
  FmRole m_deployRole;
  FmInputs m_in;
  FmGroundCmd m_cmd;
  RocketTypes::FlightModeId m_lastMode;
  U32 m_sepSeq;
  U32 m_chuteSeq;
  U32 m_tlmDiv;
  bool m_warnedIncomplete;
  F64 m_lastMpu_s;
  U8 m_usBreakwireGpio;
  U8 m_dsBreakwireGpio;
  U32 m_discreteCount;
  ResetCause m_resetCause;
  IRecoveryHooks* m_hooks;
};

}  // namespace Mcu

#endif
