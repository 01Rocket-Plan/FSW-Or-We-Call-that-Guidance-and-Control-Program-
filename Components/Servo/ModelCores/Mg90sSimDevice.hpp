// =============================================================================
// Mg90sSimDevice.hpp
//
// Device-level MG90S simulator: converts commanded pulse -> shaft angle with
// slew-rate limit. Pure math, no bus / GPIO. Used by ServoDriverSim so SIL
// telemetry shows motion (not just commanded us).
// =============================================================================
#ifndef COMPONENTS_SERVO_MODELCORES_MG90SSIMDEVICE_HPP_
#define COMPONENTS_SERVO_MODELCORES_MG90SSIMDEVICE_HPP_

#include <cstdint>

#include "Components/Servo/ModelCores/Mg90sCore.hpp"

namespace Components {

class Mg90sSimDevice {
 public:
  static constexpr uint8_t kMaxChannels = 4;
  // Datasheet-nominal (MG90S 0.10 s / 60 deg @ 4.8 V -> 600 deg/s). NOT measured
  // on vehicle; tunable via test/telemetry.
  // Source: TowerPro MG90S datasheet, "Operating speed: 0.1 s/60 degree (4.8 V)"
  //   https://components101.com/sites/default/files/component_datasheet/MG90S-Datasheet.pdf
  // Same datasheet: stall torque 1.8 kgf·cm (4.8 V) / 2.2 kgf·cm (6 V), dead band 5 µs
  //   (informational; not modelled by this slew sim).
  static constexpr float kSlewDegPerSec = 600.0f;

  Mg90sSimDevice();

  // Commanded pulse from driver (µs). Defensively re-clamped inside.
  void setCommandPulseUs(uint8_t ch, uint16_t pulse_us);

  // Advance simulation by dt_s. Caller derives dt from sched ticks
  // (e.g. 0.02 s @ 50 Hz). dt_s == 0 is a no-op.
  void tick(float dt_s);

  float angleDeg(uint8_t ch) const;
  uint16_t measuredPulseUs(uint8_t ch) const;  // angle -> pulse via Mg90sCore

 private:
  Mg90sCore core_;
  uint16_t commanded_us_[kMaxChannels];
  float angle_deg_[kMaxChannels];
};

}  // namespace Components

#endif  // COMPONENTS_SERVO_MODELCORES_MG90SSIMDEVICE_HPP_
