// =============================================================================
// Mg90sCore.hpp
//
// Pure C++14 core for the MG90S model: pulse clamp / map helpers only.
// No F' / no ESP-IDF / no sleeps / no system time / no dynamic allocation.
// Threading: single-threaded; caller serializes calls.
//
// Angle convention: 0 deg == neutral (kNeutralUs), linear map across
// [kPulseMinUs, kPulseMaxUs] over [-kTravelDeg/2, +kTravelDeg/2].
// =============================================================================
#ifndef COMPONENTS_SERVO_MODELCORES_MG90SCORE_HPP_
#define COMPONENTS_SERVO_MODELCORES_MG90SCORE_HPP_

#include <cstdint>

namespace Components {

// Numeric values MUST match FPP ServoTypes / servo spec sheet.
struct Mg90sLimits {
  static constexpr uint16_t kPulseMinUs = 1000;
  static constexpr uint16_t kPulseMaxUs = 2000;
  static constexpr uint16_t kNeutralUs = 1500;
  static constexpr uint16_t kPwmHz = 50;
  // 行程 180°「定位型」（Edward 2026-11-11：手上的 360° 是連續旋轉版，不能定位 → 改買 180° 定位型）。
  // 1000–2000 µs ↔ −90°…+90°。MG90S：金屬齒輪 9 g 級，PWM 週期 20 ms（50 Hz）、duty 1–2 ms
  // （TowerPro MG90S datasheet: https://components101.com/sites/default/files/component_datasheet/MG90S-Datasheet.pdf ）。
  // 行程 180° 依 EDN 規格整理（https://www.edn.com/micro-servo/ ，Rotation: 180°）；冷測再確認。
  // 連續旋轉版不得用於尾翼／雲台／分離。
  static constexpr float kTravelDeg = 180.0f;
};

class Mg90sCore {
 public:
  Mg90sCore() = default;

  // Clamp raw command into [kPulseMinUs, kPulseMaxUs].
  // Sets clamped=true iff the input was out of range.
  uint16_t clampPulseUs(uint16_t raw_us, bool& clamped) const;

  // Linear map pulse -> angle. Input pulse is clamped first.
  float pulseToAngleDeg(uint16_t pulse_us) const;

  // Linear map angle -> pulse. Angle saturates at +/- kTravelDeg/2.
  uint16_t angleToPulseUs(float angle_deg) const;

  uint16_t neutralUs() const { return Mg90sLimits::kNeutralUs; }
  uint16_t pwmHz() const { return Mg90sLimits::kPwmHz; }
};

}  // namespace Components

#endif  // COMPONENTS_SERVO_MODELCORES_MG90SCORE_HPP_
