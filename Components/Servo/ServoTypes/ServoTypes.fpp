@ Servo formal identity types (model / role / channel enums and per-model pulse constants).
@ Used by ServoDriver, SepServoDriver, and their Sim shells so the MCU/compiler knows
@ which physical servo each topology instance is (SG90 TAIL vs MG92B SEP vs SG90 CHUTE).
module Components {

  @ Hardware model of the servo actuator.
  @ MG996R (=1) is kept only so the numeric values stay stable for telemetry;
  @ no driver accepts it any more (separation is MG92B since PINMAP v1.0).
  enum ServoModel { SG90 = 0, MG996R = 1, MG92B = 2 }

  @ Deployment role of a driver instance.
  @ GIMBAL (=1) is kept only so the numeric values stay stable for telemetry;
  @ the US gimbal is cancelled (PINMAP §1) and no driver accepts GIMBAL any more.
  @ CHUTE (=3): US parachute SG90 (ChuteServoDriver).
  enum ServoRole { TAIL = 0, GIMBAL = 1, SEP = 2, CHUTE = 3 }

  @ DS tail fin channels (ServoDriver role=TAIL, channel_count=4)
  enum TailChannel { TAIL_1, TAIL_2, TAIL_3, TAIL_4 }

  @ US parachute channel (ChuteServoDriver role=CHUTE): 1×SG90, UsMcu GPIO4, LEDC ch 0.
  enum ChuteChannel { CHUTE_US }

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

  @ US chute defaults: closed = neutral; open = neutral + 90° (PINMAP §1「轉 90°」)
  @ = 2000 µs. Open/close angles and direction are TBD (PINMAP §8 item 5);
  @ if the mechanism turns the other way set open = 1000. TODO verify on bench.
  constant SG90_CHUTE_CLOSED_US = 1500
  constant SG90_CHUTE_OPEN_US = 2000

}
