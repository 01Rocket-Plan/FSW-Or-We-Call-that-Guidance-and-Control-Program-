// =============================================================================
// Mg90sCore.cpp
// =============================================================================
#include "Components/Servo/ModelCores/Mg90sCore.hpp"

#include <cmath>

namespace Components {

uint16_t Mg90sCore::clampPulseUs(uint16_t raw_us, bool& clamped) const {
  clamped = false;
  if (raw_us < Mg90sLimits::kPulseMinUs) {
    clamped = true;
    return Mg90sLimits::kPulseMinUs;
  }
  if (raw_us > Mg90sLimits::kPulseMaxUs) {
    clamped = true;
    return Mg90sLimits::kPulseMaxUs;
  }
  return raw_us;
}

float Mg90sCore::pulseToAngleDeg(uint16_t pulse_us) const {
  bool dummy = false;
  const uint16_t p = clampPulseUs(pulse_us, dummy);
  const float span_us =
      static_cast<float>(Mg90sLimits::kPulseMaxUs - Mg90sLimits::kPulseMinUs);
  const float offset_us =
      static_cast<float>(static_cast<int>(p) - static_cast<int>(Mg90sLimits::kNeutralUs));
  // Angle relative to neutral: full span maps to +/- kTravelDeg/2.
  return (offset_us / span_us) * Mg90sLimits::kTravelDeg;
}

uint16_t Mg90sCore::angleToPulseUs(float angle_deg) const {
  const float half_travel = 0.5f * Mg90sLimits::kTravelDeg;
  if (angle_deg <= -half_travel) {
    return Mg90sLimits::kPulseMinUs;
  }
  if (angle_deg >= half_travel) {
    return Mg90sLimits::kPulseMaxUs;
  }
  const float span_us =
      static_cast<float>(Mg90sLimits::kPulseMaxUs - Mg90sLimits::kPulseMinUs);
  const float pulse = static_cast<float>(Mg90sLimits::kNeutralUs) +
                      (angle_deg / Mg90sLimits::kTravelDeg) * span_us;
  // Guard rounding edge cases against hard limits.
  if (pulse <= static_cast<float>(Mg90sLimits::kPulseMinUs)) {
    return Mg90sLimits::kPulseMinUs;
  }
  if (pulse >= static_cast<float>(Mg90sLimits::kPulseMaxUs)) {
    return Mg90sLimits::kPulseMaxUs;
  }
  return static_cast<uint16_t>(std::lround(pulse));
}

}  // namespace Components
