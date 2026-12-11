@ Servo formal identity types (model / role / channel enums and per-model pulse constants).
@ Used by ServoDriver, SepServoDriver, and their Sim shells so the MCU/compiler knows
@ which physical servo each topology instance is (MG90S TAIL vs SG90 GIMBAL vs MG996R SEP).
module Components {

  @ Hardware model of the servo actuator
  @ MG90S 接在最後，SG90=0／MG996R=1 的數值不變（SimCore 以 U8 對應）
  enum ServoModel { SG90, MG996R, MG90S }

  @ Deployment role of a driver instance
  enum ServoRole { TAIL, GIMBAL, SEP }

  @ DS tail fin channels (ServoDriver role=TAIL, channel_count=4)
  enum TailChannel { TAIL_1, TAIL_2, TAIL_3, TAIL_4 }

  @ US camera gimbal channels (ServoDriver role=GIMBAL, channel_count=2)
  enum GimbalChannel { PITCH, ROLL }

  @ DS interstage separation channels (SepServoDriver role=SEP)
  @ 3×MG996R 環排 120°（SSS §7；Edward 2026-11-10：120° 比 90° 不容易讓擋板互卡）
  enum SepChannel { SEP_1, SEP_2, SEP_3 }

  @ SG90 pulse / rate constants (µs, Hz). Separate from MG996R even when numeric values match.
  constant SG90_PULSE_MIN_US = 1000
  constant SG90_PULSE_MAX_US = 2000
  constant SG90_NEUTRAL_US = 1500
  constant SG90_PWM_HZ = 50

  @ MG90S pulse / rate constants (µs, Hz). Separate from SG90 even when numeric values match.
  @ TowerPro MG90S datasheet: PWM period 20 ms (50 Hz), duty 1–2 ms.
  constant MG90S_PULSE_MIN_US = 1000
  constant MG90S_PULSE_MAX_US = 2000
  constant MG90S_NEUTRAL_US = 1500
  constant MG90S_PWM_HZ = 50

  @ MG996R pulse / rate constants (µs, Hz). lock/fire use min/max; neutral kept for symmetry.
  constant MG996R_PULSE_MIN_US = 1000
  constant MG996R_PULSE_MAX_US = 2000
  constant MG996R_NEUTRAL_US = 1500
  constant MG996R_PWM_HZ = 50

}
