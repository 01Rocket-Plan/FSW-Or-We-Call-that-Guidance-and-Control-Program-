// ChuteServoDriver.hpp — US parachute SG90 (CHUTE_US), once-only. Base 0x3200 (former gimbal slot).
// Logic lives in ChuteCore (shared with ChuteServoDriverSim).
#ifndef COMPONENTS_CHUTESERVODRIVER_HPP
#define COMPONENTS_CHUTESERVODRIVER_HPP

#include "Components/Servo/ChuteCore/ChuteCore.hpp"
#include "Components/Servo/ChuteServoDriver/ChuteServoDriverComponentAc.hpp"
#include "Components/Servo/Pwm/PwmOut.hpp"

namespace Components {

class ChuteServoDriver final : public ChuteServoDriverComponentBase,
                               private ChuteServo::IChuteHw,
                               private ChuteServo::IChuteSink {
 public:
  explicit ChuteServoDriver(const char* compName);
  ~ChuteServoDriver() override = default;

  //! 覆寫板級腳位（預設 ServoPwmPins::CHUTE_*）
  void configure(U8 gpio, U8 ledcCh, U8 ledcTimerId);

 private:
  void schedIn_handler(FwIndexType portNum, U32 context) override;
  void cmdIn_handler(FwIndexType portNum, const RocketTypes::ChuteCmd& c) override;
  void uvIn_handler(FwIndexType portNum, const RocketTypes::UvState& st) override;
  void parameterUpdated(FwPrmIdType id) override;
  void parametersLoaded() override;

  void loadParams();
  void writeTlm();

  bool selfTestDone(bool& fail) override;
  void pwmOut(uint16_t used_us) override;
  void evEnterReady() override;
  void evEnterFault(ChuteServo::FaultReason r) override;
  void evCmdDropped(uint32_t seq, ChuteServo::DropReason r) override;
  void evChuteDeployed(uint16_t open_us) override;
  void evChuteAlreadyDeployed() override;
  void evUvSeen(ChuteServo::UvState st) override;
  void evModelRoleMismatch(ChuteServo::ServoModel model, ChuteServo::ServoRole role) override;

  ChuteServo::ChuteCore m_core;
  PwmOut m_pwm;
  PwmOutChannel m_ch;
  U8 m_timer;
  bool m_started = false;
  bool m_pwmOk = false;
  U32 m_tlmDiv = 0;
  Components::ServoModel m_model;
  Components::ServoRole m_role;
};

}  // namespace Components
#endif
