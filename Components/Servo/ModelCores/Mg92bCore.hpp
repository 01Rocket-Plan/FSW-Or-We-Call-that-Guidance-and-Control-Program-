// =============================================================================
// Mg92bCore.hpp
//
// Pure C++14 core for the TowerPro MG92B model (DS interstage separation,
// 2×MG92B left/right, docs/hardware/PINMAP.md): pulse clamp / map helpers plus
// lock/fire default accessors. No F' / no ESP-IDF / no sleeps / no time.
//
// Separation fire-once / NV semantics live in SepServoDriver / SepSimCore,
// NOT here:
//   - after fire_hold_s the channel STAYS at fire_us (no return to lock);
//   - at boot, an already-released channel outputs lock_us and does not re-fire;
//   - NvFlags set failure → stay at lock_us, allow retry.
// This core only supplies pulse clamp/map and lock/fire pulse accessors.
// =============================================================================
#ifndef COMPONENTS_SERVO_MODELCORES_MG92BCORE_HPP_
#define COMPONENTS_SERVO_MODELCORES_MG92BCORE_HPP_

#include <cstdint>

namespace Components {

struct Mg92bLimits {
  // Pulse range / travel: the TowerPro MG92B product page
  // (https://towerpro.com.tw/product/mg92b/) does NOT publish pulse width or
  // travel. Reuse the project convention 1000–2000 µs, neutral 1500 µs, 50 Hz,
  // 180° positional (same as Sg90Core). Adafruit (distributor, MG92B listing
  // https://www.adafruit.com/product/2307) describes ~180° with 1.5 ms middle,
  // ~1 ms / ~2 ms ends. TODO verify on bench.
  static constexpr uint16_t kPulseMinUs = 1000;
  static constexpr uint16_t kPulseMaxUs = 2000;
  static constexpr uint16_t kNeutralUs = 1500;
  static constexpr uint16_t kPwmHz = 50;  // pulse cycle 20 ms (TODO verify on bench)
  static constexpr float kTravelDeg = 180.0f;  // TODO verify on bench

  // Release: PINMAP §1 "分離時長臂往外轉 5～10°". Default = middle of range 7.5°.
  // 7.5° × (2000−1000) µs / 180° = 41.67 µs → 42 µs.
  // Lock/release pulse and direction are TBD (PINMAP §8 item 5): default lock =
  // neutral 1500 µs, default fire = 1500 + 42 = 1542 µs, i.e. assumes increasing
  // pulse turns the long arm outward. Bench must confirm; if a side turns the
  // other way, set fire_us below lock_us via parameters (TODO verify on bench).
  static constexpr float kReleaseDegDefault = 7.5f;
  static constexpr uint16_t kReleaseDeltaUs = 42;
  static constexpr uint16_t kLockUs = kNeutralUs;
  static constexpr uint16_t kFireUs = kNeutralUs + kReleaseDeltaUs;
};

class Mg92bCore {
 public:
  Mg92bCore() = default;

  uint16_t clampPulseUs(uint16_t raw_us, bool& clamped) const;

  float pulseToAngleDeg(uint16_t pulse_us) const;
  uint16_t angleToPulseUs(float angle_deg) const;

  uint16_t lockPulseUs() const { return Mg92bLimits::kLockUs; }
  uint16_t firePulseUs() const { return Mg92bLimits::kFireUs; }
  uint16_t neutralUs() const { return Mg92bLimits::kNeutralUs; }
  uint16_t pwmHz() const { return Mg92bLimits::kPwmHz; }
};

}  // namespace Components

#endif  // COMPONENTS_SERVO_MODELCORES_MG92BCORE_HPP_
