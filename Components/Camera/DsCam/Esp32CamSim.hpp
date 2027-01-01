// Esp32CamSim：同一 Esp32CamCore + Esp32CamSimDevice
#ifndef COMPONENTS_CAMERA_DSCAM_ESP32CAMSIM_HPP
#define COMPONENTS_CAMERA_DSCAM_ESP32CAMSIM_HPP

#include "Components/Camera/DsCam/Esp32CamCmd.hpp"
#include "Components/Camera/DsCam/Esp32CamCore.hpp"
#include "Components/Camera/DsCam/Esp32CamSimComponentAc.hpp"
#include "Components/Camera/DsCam/Esp32CamSimDevice.hpp"

namespace Components {

class Esp32CamSim final : public Esp32CamSimComponentBase, private ICamSink {
 public:
  explicit Esp32CamSim(const char* compName);
  ~Esp32CamSim() override = default;

  //! SIL 部署用（沒有 DsMcu 送 CamLink 指令）：開機自動上電一次、READY 後自動開始擷取一次。
  //! 之後 RESET／CAPTURE_STOP 照指令走。真機元件 Esp32Cam 沒有這個。
  void configureSil(bool autoPowerOn, bool autoCapture);

  //! 部署設定型號與角色（上下級共用同一個 Sim）：DsCam 用 DS_CAM、UsCam 用 US_CAM，型號都是 XIAO_ESP32S3。
  //! 同時設定核心與模擬器件回報的 model／role（自檢時比對）。請在 startTasks 前呼叫。
  void configureIdentity(CamModel model, CamRole role);

 private:
  void sched1Hz_handler(FwIndexType portNum, U32 context) override;
  void sched100Hz_handler(FwIndexType portNum, U32 context) override;

  void POWER_ON_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
  void RESET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
  void CAPTURE_START_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
  void CAPTURE_STOP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
  void STOP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
  void SIM_INJECT_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 fault) override;
  void SIM_SET_FRAME_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 enable) override;

  void onStateChange(CamState from, CamState to) override;
  void onFault(CamFault code, uint32_t detail) override;
  void onPhotoEmitted(uint32_t photoNumber, uint32_t recFrameRef) override;
  void onSensorDetected(CamSensor sensor, uint16_t pid) override;
  void onRecoverAttempt(uint32_t attempt, uint32_t limit) override;

  void parameterUpdated(FwPrmIdType id) override;
  void parametersLoaded() override;
  void loadParams();

  void writeTlm();
  void respond(FwOpcodeType opCode, U32 cmdSeq, Esp32CamCmdResult r);

  Esp32CamSimDevice m_dev;
  Esp32CamCore m_core;
  bool m_autoPowerOn = false;
  bool m_autoCapture = false;
};

}  // namespace Components
#endif
