// =============================================================================
// Mg92bSimDevice.cpp
// =============================================================================
#include "Components/Servo/ModelCores/Mg92bSimDevice.hpp"

#include <cmath>

namespace Components {

Mg92bSimDevice::Mg92bSimDevice() : core_() {
  for (uint8_t ch = 0; ch < kMaxChannels; ++ch) {
    commanded_us_[ch] = Mg92bLimits::kNeutralUs;
    angle_deg_[ch] = 0.0f;  // neutral
  }
}

void Mg92bSimDevice::setCommandPulseUs(uint8_t ch, uint16_t pulse_us) {
  if (ch >= kMaxChannels) {
    return;
  }
  // Defensive re-clamp even if caller already clamped (units: µs).
  // SEP lock/fire policy lives in SepServoDriver / SepSimCore, not here.
  bool clamped = false;
  commanded_us_[ch] = core_.clampPulseUs(pulse_us, clamped);
  (void)clamped;
}

void Mg92bSimDevice::tick(float dt_s) {
  if (!(dt_s > 0.0f)) {
    return;
  }
  const float max_step = kSlewDegPerSec * dt_s;
  for (uint8_t ch = 0; ch < kMaxChannels; ++ch) {
    const float target = core_.pulseToAngleDeg(commanded_us_[ch]);
    const float delta = target - angle_deg_[ch];
    if (std::fabs(delta) <= max_step) {
      angle_deg_[ch] = target;
    } else {
      angle_deg_[ch] += (delta > 0.0f) ? max_step : -max_step;
    }
  }
}

float Mg92bSimDevice::angleDeg(uint8_t ch) const {
  if (ch >= kMaxChannels) {
    return 0.0f;
  }
  return angle_deg_[ch];
}

uint16_t Mg92bSimDevice::measuredPulseUs(uint8_t ch) const {
  if (ch >= kMaxChannels) {
    return Mg92bLimits::kNeutralUs;
  }
  return core_.angleToPulseUs(angle_deg_[ch]);
}

}  // namespace Components
