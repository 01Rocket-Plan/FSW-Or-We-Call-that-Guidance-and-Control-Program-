// ======================================================================
// \title  ServoPwmPins.hpp
// \author 伺服馬達驅動組（Evgeny）
// \brief  LEDC GPIO／通道／timer 設定常數（勿寫死在驅動內）
//
// 腳位依 docs/hardware/PINMAP.md（v1.0 硬體基準，ESP32-S3-WROOM-1-N8R8）。
// ======================================================================
#ifndef COMPONENTS_SERVO_PWM_SERVOPWMPINS_HPP
#define COMPONENTS_SERVO_PWM_SERVOPWMPINS_HPP

#include "Fw/FPrimeBasicTypes.hpp"

namespace Components {
namespace ServoPwmPins {

//! 未指派腳位（勿用 0：ESP32 GPIO0 為合法腳）
constexpr U8 kUnassigned = 0xFF;

// ----------------------------------------------------------------------
// 全域 LEDC 政策（ESP32-S3）
// ESP32-S3 的 LEDC 只有 low-speed 模式（PINMAP §2）；共用 timer 0；50 Hz。
// 14-bit：50 Hz × 2^14 = 819.2 kHz，遠低於 LEDC 時脈，解析度合法。
// ----------------------------------------------------------------------
constexpr U8 kLedcTimerShared = 0;   //!< 共用 timer 0
constexpr U16 kPwmHz = 50;
constexpr U8 kResBits = 14;

//! DS 尾翼 SG90（ServoDriver base 0x3000）— TAIL_1..4
//! PINMAP §3：GPIO 4,5,6,7；LEDC ch 0–3
constexpr U8 TAIL_GPIO[4] = {4, 5, 6, 7};
constexpr U8 TAIL_LEDC_CH[4] = {0, 1, 2, 3};
constexpr U8 TAIL_LEDC_TIMER = kLedcTimerShared;

//! DS 級間分離 MG92B（SepServoDriver base 0x3100）— SEP_L（左）、SEP_R（右）
//! PINMAP §3：SEP_L GPIO15 LEDC ch 4；SEP_R GPIO16 LEDC ch 5
constexpr U8 SEP_GPIO[2] = {15, 16};
constexpr U8 SEP_LEDC_CH[2] = {4, 5};
constexpr U8 SEP_LEDC_TIMER = kLedcTimerShared;

//! US 雲台 SG90（ServoDriver 實例 base 0x3200）— PITCH／ROLL
//! 上級雲台已取消（PINMAP §1）；這組常數留給 S2 移除，本次（S1）不動。
//! 舊 MCU 組 v0.1 草案腳位，不能用在 ESP32-S3。
constexpr U8 GIMBAL_GPIO[2] = {25, 26};
constexpr U8 GIMBAL_LEDC_CH[2] = {0, 1};
constexpr U8 GIMBAL_LEDC_TIMER = kLedcTimerShared;

}  // namespace ServoPwmPins
}  // namespace Components

#endif
