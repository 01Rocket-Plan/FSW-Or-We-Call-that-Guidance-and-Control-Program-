// =============================================================================
// Mg92bCore.cpp
// =============================================================================
#include "Components/Servo/ModelCores/Mg92bCore.hpp"

#include <cmath>

namespace Components {

uint16_t Mg92bCore::clampPulseUs(uint16_t raw_us, bool& clamped) const {
  clamped = false;
  if (raw_us < Mg92bLimits::kPulseMinUs) {
    clamped = true;
    return Mg92bLimits::kPulseMinUs;
  }
  if (raw_us > Mg92bLimits::kPulseMaxUs) {
    clamped = true;
    return Mg92bLimits::kPulseMaxUs;
  }
  return raw_us;
}

float Mg92bCore::pulseToAngleDeg(uint16_t pulse_us) const {
  bool dummy = false;
  const uint16_t p = clampPulseUs(pulse_us, dummy);
  const float span_us =
      static_cast<float>(Mg92bLimits::kPulseMaxUs - Mg92bLimits::kPulseMinUs);
  const float offset_us =
      static_cast<float>(static_cast<int>(p) - static_cast<int>(Mg92bLimits::kNeutralUs));
  return (offset_us / span_us) * Mg92bLimits::kTravelDeg;
}

uint16_t Mg92bCore::angleToPulseUs(float angle_deg) const {
  const float half_travel = 0.5f * Mg92bLimits::kTravelDeg;
  if (angle_deg <= -half_travel) {
    return Mg92bLimits::kPulseMinUs;
  }
  if (angle_deg >= half_travel) {
    return Mg92bLimits::kPulseMaxUs;
  }
  const float span_us =
      static_cast<float>(Mg92bLimits::kPulseMaxUs - Mg92bLimits::kPulseMinUs);
  const float pulse = static_cast<float>(Mg92bLimits::kNeutralUs) +
                      (angle_deg / Mg92bLimits::kTravelDeg) * span_us;
  if (pulse <= static_cast<float>(Mg92bLimits::kPulseMinUs)) {
    return Mg92bLimits::kPulseMinUs;
  }
  if (pulse >= static_cast<float>(Mg92bLimits::kPulseMaxUs)) {
    return Mg92bLimits::kPulseMaxUs;
  }
  return static_cast<uint16_t>(std::lround(pulse));
}

}  // namespace Components
