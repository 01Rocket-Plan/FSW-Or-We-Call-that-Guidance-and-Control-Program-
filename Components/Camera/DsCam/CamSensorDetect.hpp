// CamSensorDetect：XIAO ESP32S3 Sense 相機板的開機感測器自動偵測（OV2640／OV3660）。
// 上下級相機板都是 XIAO ESP32S3（docs/hardware/PINMAP.md §7：影像感測器為「XIAO ESP32S3 Sense 相機」）。
// 首席 2026-12-31 決定：兩種感測器都支援，依 esp32-camera 讀到的 sensor PID 自動判斷。
//
// 出處：espressif/esp32-camera v2.1.9（commit b3f7fe8）
//   - driver/include/sensor.h：OV2640_PID = 0x26、OV3660_PID = 0x3660
//   - sensors/ov2640.c esp32_camera_ov2640_detect()：選 bank 1（寫 0xFF = 0x01）後讀 8-bit 暫存器 0x0A 當 PID
//   - sensors/ov3660.c esp32_camera_ov3660_detect()：讀 16-bit 暫存器 0x300A／0x300B，PID = (h << 8) | l
// 本檔只做 PID → 感測器的對照；SCCB 讀取由呼叫端（真機韌體或 Sim）提供，這裡不碰匯流排。
//
// 解析度 640×480、JPEG_QUALITY 與時序沿用 OV2640 設定（CamTiming.hpp）；OV3660 目前不另外調參數。
// 純 constexpr：不配置記憶體、不讀系統時間。
#ifndef COMPONENTS_CAMERA_DSCAM_CAMSENSORDETECT_HPP
#define COMPONENTS_CAMERA_DSCAM_CAMSENSORDETECT_HPP

#include "Components/Camera/CamTypes/CamSensorEnumAc.hpp"
#include <cstdint>

namespace Components {
namespace CamSensorDetect {

//! [esp32-camera driver/include/sensor.h] OV2640_PID
constexpr uint16_t kOv2640Pid = 0x26;
//! [esp32-camera driver/include/sensor.h] OV3660_PID
constexpr uint16_t kOv3660Pid = 0x3660;

//! PID → 感測器。認得回傳 true 並寫出 out；不認得回傳 false（out 不變）。
constexpr bool sensorFromPid(uint16_t pid, CamSensor& out) {
  if (pid == kOv2640Pid) {
    out = CamSensor::OV2640;
    return true;
  }
  if (pid == kOv3660Pid) {
    out = CamSensor::OV3660;
    return true;
  }
  return false;
}

}  // namespace CamSensorDetect

//! 感測器 PID 來源。Sim 由 Esp32CamSimDevice 提供；真機 Esp32Cam 目前沒有接（沒有來源就不偵測、不發事件）。
class ICamSensorProbe {
 public:
  virtual ~ICamSensorProbe() = default;
  virtual uint16_t readSensorPid() = 0;
};

}  // namespace Components
#endif
