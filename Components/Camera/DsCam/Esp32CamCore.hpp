// Esp32CamCore：相機驅動核心（上下級 XIAO ESP32S3 共用；原為 ESP32-CAM），與 F´ 無關，可在 host 測試
// 規則：不 sleep、不讀系統時間、不配置記憶體；時間以 tick 由呼叫端注入。
// 狀態機於 1 Hz tick；錄影通知（recFrameCount）於 100 Hz tick。
// 影像埠照片另用 photoCount 連續編號（issue #75），不與錄影共用計數器。
// ICamLink（I2C）只傳指令／狀態／幀數通知；完整錄影與地面預覽在相機側
// （見 ILocalSdStore／IGroundPreviewLink），不得經 ICamLink 或飛控遙測傳像素。
#ifndef COMPONENTS_CAMERA_DSCAM_ESP32CAMCORE_HPP
#define COMPONENTS_CAMERA_DSCAM_ESP32CAMCORE_HPP

// 型別來自 FPP 自動碼（../CamTypes/CamTypes.fpp，issue #36）
#include "Components/Camera/CamTypes/CamChunkFlagEnumAc.hpp"
#include "Components/Camera/CamTypes/CamFaultEnumAc.hpp"
#include "Components/Camera/CamTypes/CamModelEnumAc.hpp"
#include "Components/Camera/CamTypes/CamRoleEnumAc.hpp"
#include "Components/Camera/CamTypes/CamStateEnumAc.hpp"
#include "Components/Camera/CamTypes/CamStatusSerializableAc.hpp"
#include "Components/Camera/CamTypes/CamSensorEnumAc.hpp"
#include "Components/Camera/DsCam/CamSensorDetect.hpp"
#include "Components/Camera/DsCam/ICamLink.hpp"
#include "Components/Camera/DsCam/Esp32CamImageStreamer.hpp"
#include <cstdint>

namespace Components {

class ICamSink {
 public:
  virtual ~ICamSink() = default;
  virtual void onStateChange(CamState from, CamState to) = 0;
  virtual void onFault(CamFault code, uint32_t detail) = 0;
  // 影像埠成功送出一張完整照片（issue #75）。預設無動作。
  virtual void onPhotoEmitted(uint32_t photoNumber, uint32_t recFrameRef) {
    (void)photoNumber;
    (void)recFrameRef;
  }
  // 開機感測器偵測成功（POWER_ON 與 FAULT 自動重試時，每次偵測成功各發一次）。pid 是讀到的 sensor PID。預設無動作。
  virtual void onSensorDetected(CamSensor sensor, uint16_t pid) {
    (void)sensor;
    (void)pid;
  }
  // FAULT 自動重試：每次重進 INIT 前通知（attempt＝1..R）。預設無動作。
  virtual void onRecoverAttempt(uint32_t attempt, uint32_t limit) {
    (void)attempt;
    (void)limit;
  }
};

class Esp32CamCore {
 public:
  static constexpr uint8_t kDefaultMissLimit = 3;     // N
  static constexpr uint32_t kDefaultFrameLimit = 20;  // M（100 Hz ticks）
  static constexpr uint32_t kDefaultI2cClockHz = 400000;

  Esp32CamCore();

  void configure(CamModel model, CamRole role, uint8_t missLimit, uint32_t frameLimit);
  void setI2cClockHz(uint32_t hz);
  uint32_t i2cClockHz() const { return m_i2c.clockHz; }
  const CamI2cConfig& i2cConfig() const { return m_i2c; }

  void setLink(ICamLink* link) { m_link = link; }
  void setSink(ICamSink* sink) { m_sink = sink; }
  // 感測器 PID 來源；nullptr＝不偵測（真機 Esp32Cam 目前如此）
  void setSensorProbe(ICamSensorProbe* probe) { m_probe = probe; }

  // FAULT 自動重試（自舊上級 OV7670 驅動 Ov7670Core::stepFault 移入；K＝5、R＝3）。
  // 開啟時：FAULT 中每 K 個 1 Hz tick 重進 INIT 一次，最多 R 次；第 R 次之後再過 K 個 tick 仍在 FAULT 就鎖住，只有 RESET 能清。
  // 預設依角色：US_CAM 開、DS_CAM 關（DS_CAM 維持原本「FAULT 後停在 FAULT」的行為）。
  static constexpr uint32_t kDefaultFaultRecoverK = 5;
  static constexpr uint32_t kDefaultFaultRecoverR = 3;
  void setFaultRecover(bool enabled, uint32_t k, uint32_t r);
  void setFaultRecoverAuto(uint32_t k, uint32_t r);  // 依角色決定開關
  bool faultRecoverEnabled() const { return m_recoverEnabled; }
  uint32_t recoverAttempts() const { return m_recoverAttempts; }
  bool recoverLatched() const { return m_recoverLatched; }

  void tick1Hz();
  void tick100Hz();

  // 回傳 false = EXECUTION_ERROR（狀態不允許）
  bool powerOn();
  bool reset();
  bool captureStart();
  bool captureStop();
  // STOP（自舊上級 OV7670 驅動移入，兩個角色都有）：任何狀態都回到 OFF 並停止擷取；
  // 不清 frameCount／photoCount、不清 fault（與 RESET 不同）。之後要 POWER_ON 才能再啟動。
  void stop();
  // 過大／壞幀：事件 only，不進 FAULT（CamFault::FRAME_TRUNCATED）
  void notifyFrameTruncated(uint32_t length);
  // 2KB 分塊影像輸出（對齊 CamImageOut）；截斷則不計 photoCount、維持 READY
  void setImageChunkSink(ICamImageChunkSink* sink) { m_streamer.setSink(sink); }
  void setFrameMaxBytes(uint32_t n) { m_streamer.setFrameMaxBytes(n); }
  uint32_t frameMaxBytes() const { return m_streamer.frameMaxBytes(); }
  bool ingestCapturedFrame(const uint8_t* data, uint32_t length);
  uint32_t lastImageChunkCount() const { return m_streamer.lastChunkCount(); }

  CamStatus status() const;
  CamState state() const { return m_state; }
  CamFault fault() const { return m_fault; }
  // 本機錄影通知次數（ICamLink FRAME_NOTIFY）。CamStatus.frameCount 也是這個。
  uint32_t recFrameCount() const { return m_recFrameCount; }
  // 舊名：等同 recFrameCount()（不是照片編號）
  uint32_t frameCount() const { return m_recFrameCount; }
  // 影像埠成功送出的照片張數；imageOut.frameNumber 從 1 連續編號（缺號＝照片遺失／截斷未計入）
  uint32_t photoCount() const { return m_photoCount; }
  // 最近一張成功照片送出時已收到的錄影幀數（0＝當時還沒有錄影幀）
  uint32_t lastPhotoRecFrameRef() const { return m_lastPhotoRecFrameRef; }
  bool captureOn() const { return m_captureOn; }
  // 最近一次成功偵測的感測器；detectedSensorValid() 為 false 時無意義
  CamSensor detectedSensor() const { return m_sensor; }
  bool detectedSensorValid() const { return m_sensorValid; }
  uint16_t lastSensorPid() const { return m_sensorPid; }

 private:
  void enter(CamState s);
  void enterFault(CamFault f, uint32_t detail);
  void sendHandshake();
  void detectSensor();
  void stepFaultRecover();
  void applyRecoverAuto();
  void checkSelftest();
  bool pullByte(uint8_t* out);
  bool consumeFrameNotify();

  ICamLink* m_link = nullptr;
  ICamSink* m_sink = nullptr;
  ICamSensorProbe* m_probe = nullptr;
  CamSensor m_sensor = CamSensor::OV2640;
  bool m_sensorValid = false;
  uint16_t m_sensorPid = 0;

  CamState m_state = CamState::OFF;
  CamFault m_fault = CamFault::NONE;
  uint32_t m_recFrameCount = 0;
  uint32_t m_photoCount = 0;
  uint32_t m_lastPhotoRecFrameRef = 0;

  CamModel m_model = CamModel::XIAO_ESP32S3;
  CamRole m_role = CamRole::DS_CAM;
  uint8_t m_missLimit = kDefaultMissLimit;
  uint32_t m_frameLimit = kDefaultFrameLimit;
  CamI2cConfig m_i2c{};

  uint8_t m_missCount = 0;
  uint32_t m_noFrameTicks = 0;
  bool m_captureOn = false;
  bool m_selftestMsgSeen = false;
  bool m_selftestFrameSeen = false;
  Esp32CamImageStreamer m_streamer;

  bool m_recoverAuto = true;
  bool m_recoverEnabled = false;  // 預設角色 DS_CAM → 關
  uint32_t m_recoverK = kDefaultFaultRecoverK;
  uint32_t m_recoverR = kDefaultFaultRecoverR;
  uint32_t m_faultTicks = 0;
  uint32_t m_recoverAttempts = 0;
  bool m_recoverLatched = false;
};

}  // namespace Components
#endif
