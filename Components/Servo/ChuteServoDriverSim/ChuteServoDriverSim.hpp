// ChuteServoDriverSim — Sim shell for ChuteServoDriver. Base 0x3280. Core: ChuteCore + Sg90SimDevice.
#ifndef COMPONENTS_CHUTESERVODRIVERSIM_HPP
#define COMPONENTS_CHUTESERVODRIVERSIM_HPP
#include "Components/Servo/ChuteCore/ChuteCore.hpp"
#include "Components/Servo/ChuteServoDriverSim/ChuteServoDriverSimComponentAc.hpp"
#include "Components/Servo/ModelCores/Sg90SimDevice.hpp"

namespace Components {

class ChuteServoDriverSim final : public ChuteServoDriverSimComponentBase,
                                 private ChuteServo::IChuteHw,
                                 private ChuteServo::IChuteSink {
 public:
  explicit ChuteServoDriverSim(const char* compName);
  ~ChuteServoDriverSim() override = default;

  //! SIL 觀察：模擬的舵機軸角度（度，0 = 中位）
  float simAngleDeg() const { return m_dev.angleDeg(0); }

 private:
  void schedIn_handler(FwIndexType portNum, U32 context) override;
  void cmdIn_handler(FwIndexType portNum, const RocketTypes::ChuteCmd& c) override;
  void uvIn_handler(FwIndexType portNum, const RocketTypes::UvState& st) override;
  void parametersLoaded() override;

  bool selfTestDone(bool& fail) override { fail = false; return true; }
  void pwmOut(uint16_t used_us) override;
  void evEnterReady() override;
  void evEnterFault(ChuteServo::FaultReason r) override;
  void evCmdDropped(uint32_t seq, ChuteServo::DropReason r) override;
  void evChuteDeployed(uint16_t open_us) override;
  void evChuteAlreadyDeployed() override;
  void evUvSeen(ChuteServo::UvState st) override;
  void evModelRoleMismatch(ChuteServo::ServoModel model, ChuteServo::ServoRole role) override;

  ChuteServo::ChuteCore m_core;
  Sg90SimDevice m_dev;  // SIL shaft-angle slew (datasheet-nominal)
  bool m_started = false;
  U32 m_tlmDiv = 0;
  U32 m_pwmDiv = 0;
  Components::ServoModel m_model;
  Components::ServoRole m_role;
};

}  // namespace Components
#endif
