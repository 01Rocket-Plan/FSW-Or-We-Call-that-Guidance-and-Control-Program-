// =============================================================================
// Mg92bSimDevice.hpp
//
// Device-level MG92B simulator: commanded pulse -> shaft angle with slew.
// Channels: 4 slots (generic); SepServoDriverSim uses SEP_L (0) and SEP_R (1) only.
// Lock/fire pulse values still come from the driver; SimDevice only follows the
// commanded pulse.
// =============================================================================
#ifndef COMPONENTS_SERVO_MODELCORES_MG92BSIMDEVICE_HPP_
#define COMPONENTS_SERVO_MODELCORES_MG92BSIMDEVICE_HPP_

#include <cstdint>

#include "Components/Servo/ModelCores/Mg92bCore.hpp"

namespace Components {

class Mg92bSimDevice {
 public:
  static constexpr uint8_t kMaxChannels = 4;
  // Datasheet-nominal, TowerPro MG92B (https://towerpro.com.tw/product/mg92b/):
  // operating speed 0.13 s/60° at 5.0 V → 60/0.13 ≈ 461.5 °/s
  // (0.08 s/60° at 6.0 V → 750 °/s). Use the slower 5.0 V figure. NOT measured
  // on vehicle.
  static constexpr float kSlewDegPerSec = 461.5f;

  Mg92bSimDevice();

  // Commanded pulse (µs). Defensively re-clamped inside.
  void setCommandPulseUs(uint8_t ch, uint16_t pulse_us);
  void tick(float dt_s);

  float angleDeg(uint8_t ch) const;
  uint16_t measuredPulseUs(uint8_t ch) const;

 private:
  Mg92bCore core_;
  uint16_t commanded_us_[kMaxChannels];
  float angle_deg_[kMaxChannels];
};

}  // namespace Components

#endif  // COMPONENTS_SERVO_MODELCORES_MG92BSIMDEVICE_HPP_
