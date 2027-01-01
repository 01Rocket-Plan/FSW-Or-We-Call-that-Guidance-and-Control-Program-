// Esp32CamSimDevice：XIAO ESP32S3 相機的 ICamLink 模擬（給 host 測試；原為 ESP32-CAM）
// 以位元組隊列回應握手與幀通知；可注入故障。影像像素不經此鏈路。
// 完整錄影 → ILocalSdStore；地面預覽 → IGroundPreviewLink。
#ifndef COMPONENTS_CAMERA_DSCAM_ESP32CAMSIMDEVICE_HPP
#define COMPONENTS_CAMERA_DSCAM_ESP32CAMSIMDEVICE_HPP

// 型別來自 FPP 自動碼（../CamTypes/CamTypes.fpp，issue #36）
#include "Components/Camera/CamTypes/CamChunkFlagEnumAc.hpp"
#include "Components/Camera/CamTypes/CamFaultEnumAc.hpp"
#include "Components/Camera/CamTypes/CamModelEnumAc.hpp"
#include "Components/Camera/CamTypes/CamRoleEnumAc.hpp"
#include "Components/Camera/CamTypes/CamStateEnumAc.hpp"
#include "Components/Camera/CamTypes/CamStatusSerializableAc.hpp"
#include "Components/Camera/DsCam/CamSensorDetect.hpp"
#include "Components/Camera/DsCam/CamTiming.hpp"
#include "Components/Camera/DsCam/Esp32CamFrame.hpp"
#include "Components/Camera/DsCam/ICamLink.hpp"
#include "Components/Camera/DsCam/IGroundPreviewLink.hpp"
#include "Components/Camera/DsCam/ILocalSdStore.hpp"
#include <cstdint>

namespace Components {

enum class Esp32CamSimFault : uint8_t {
  NONE = 0,
  SILENT = 1,
  NO_FRAMES = 2,
  WRONG_MODEL = 3,
  WRONG_ROLE = 4
};

class Esp32CamSimDevice : public ICamLink, public ICamSensorProbe {
 public:
  //! Sim 每 5 個 advance() 出一幀；Esp32CamSim 在 sched100Hz 呼叫 advance() → 一個 tick 10 ms
  static constexpr uint32_t kSimTickUs = 10000;
  static constexpr uint32_t kSimFrameIntervalTicks = 5;  // 50 ms ＝ 20 fps
  //! Sim 幀率不得超過 OV2640（ESP32-CAM 模組內建感測器）SVGA 模式最大 30 fps（CamTiming.hpp，OV2640 datasheet p.1）
  static_assert(static_cast<uint64_t>(kSimFrameIntervalTicks) * kSimTickUs * 1000ull >=
                    CamTiming::sensorMinFramePeriodNs(CamTiming::kOv2640SvgaMaxFps),
                "sim frame rate exceeds OV2640 SVGA max frame rate");
  //! ICamLink 幀通知長度（kRspFrame＋12 B header）
  static constexpr uint32_t kFrameNotifyBytes = 13;

  Esp32CamSimDevice();

  void configure(CamModel model, CamRole role);
  //! 模擬 Sense 板上的感測器 PID（預設 OV2640 的 0x26）。可設成 OV3660 的 0x3660 或其他值（模擬不認得的感測器）。
  void setSensorPid(uint16_t pid) { m_sensorPid = pid; }
  uint16_t readSensorPid() override { return m_sensorPid; }
  //! SIM_SET_FRAME（自舊 OV7670 Sim 移入）：false 時不再推出任何幀通知（自檢幀與錄影幀都不推）
  void setFramesEnabled(bool en) { m_framesEnabled = en; }
  bool framesEnabled() const { return m_framesEnabled; }
  void setFault(Esp32CamSimFault f) { m_fault = f; }
  void setLocalSd(ILocalSdStore* sd) { m_sd = sd; }
  void setPreviewLink(IGroundPreviewLink* preview) { m_preview = preview; }

  void advance();

  uint32_t send(const uint8_t* buf, uint32_t len) override;
  uint32_t recv(uint8_t* buf, uint32_t cap) override;

  uint32_t sentBytes() const { return m_sentBytes; }
  uint32_t framesPushed() const { return m_framesPushed; }
  bool capturing() const { return m_capturing; }
  // ICamLink 上送出的最大單次 payload（應只有 header，無像素 bulk）
  uint32_t maxNotifyPayload() const { return m_maxNotifyPayload; }

 private:
  void push(const uint8_t* buf, uint32_t len);
  void pushInfo();
  void pushFrame(bool selftest);

  CamModel m_model = CamModel::XIAO_ESP32S3;
  uint16_t m_sensorPid = CamSensorDetect::kOv2640Pid;
  bool m_framesEnabled = true;
  CamRole m_role = CamRole::DS_CAM;
  Esp32CamSimFault m_fault = Esp32CamSimFault::NONE;
  ILocalSdStore* m_sd = nullptr;
  IGroundPreviewLink* m_preview = nullptr;

  uint8_t m_rx[256];
  uint32_t m_rxHead = 0;
  uint32_t m_rxTail = 0;

  uint32_t m_sentBytes = 0;
  uint32_t m_framesPushed = 0;
  uint32_t m_tickCounter = 0;
  uint32_t m_maxNotifyPayload = 0;
  bool m_capturing = false;
};

}  // namespace Components
#endif
