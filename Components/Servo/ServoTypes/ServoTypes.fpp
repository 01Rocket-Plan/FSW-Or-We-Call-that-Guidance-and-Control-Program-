@ Servo formal identity types (model / role / channel enums and per-model pulse constants).
@ Used by ServoDriver, SepServoDriver, and their Sim shells so the MCU/compiler knows
@ which physical servo each topology instance is (SG90 TAIL vs SG90 GIMBAL vs MG92B SEP).
module Components {

  @ Hardware model of the servo actuator.
  @ MG996R (=1) is kept only so the numeric values stay stable for telemetry;
  @ no driver accepts it any more (separation is MG92B since PINMAP v1.0).
  enum ServoModel { SG90 = 0, MG996R = 1, MG92B = 2 }

  @ Deployment role of a driver instance
  enum ServoRole { TAIL, GIMBAL, SEP }

  @ DS tail fin channels (ServoDriver role=TAIL, channel_count=4)
  enum TailChannel { TAIL_1, TAIL_2, TAIL_3, TAIL_4 }

  @ US camera gimbal channels (ServoDriver role=GIMBAL, channel_count=2)
  enum GimbalChannel { PITCH, ROLL }

  @ DS interstage separation channels (SepServoDriver role=SEP)
  @ 2×MG92B, left and right (0°／180°); bit0 = SEP_L, bit1 = SEP_R (PINMAP §1, §3).
  enum SepChannel { SEP_L, SEP_R }

  @ SG90 pulse / rate constants (µs, Hz).
  constant SG90_PULSE_MIN_US = 1000
  constant SG90_PULSE_MAX_US = 2000
  constant SG90_NEUTRAL_US = 1500
  constant SG90_PWM_HZ = 50

  @ MG92B pulse / rate constants (µs, Hz). TowerPro MG92B page publishes no pulse
  @ range: reuse 1000–2000 µs / 1500 µs (TODO verify on bench).
  constant MG92B_PULSE_MIN_US = 1000
  constant MG92B_PULSE_MAX_US = 2000
  constant MG92B_NEUTRAL_US = 1500
  constant MG92B_PWM_HZ = 50
  @ Separation defaults: lock = neutral; release = long arm outward 7.5°
  @ (middle of PINMAP 5～10°): 7.5° × 1000 µs / 180° ≈ 42 µs → 1542 µs.
  @ Lock/release pulse and direction are TBD (PINMAP §8.5); assumes increasing
  @ pulse turns outward. TODO verify on bench.
  constant MG92B_SEP_LOCK_US = 1500
  constant MG92B_SEP_FIRE_US = 1542

}
