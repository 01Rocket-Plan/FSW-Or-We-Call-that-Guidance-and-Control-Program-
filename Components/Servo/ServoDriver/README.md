# ServoDriver

- Owner: servo group (Evgeny)
- Formal identity: params `model`/`role` from `Components/Servo/ServoTypes` — allowed `(SG90,TAIL,4)` or `(SG90,GIMBAL,2)`; else SELFTEST FAULT + `ModelRoleMismatch`
- Instances: DS tail `servoDriver` 0x3000; US gimbal `gimbalServoDriver` 0x3200
- PWM: `Components/Servo/Pwm` (pins in `ServoPwmPins.hpp`, per `docs/hardware/PINMAP.md`: tail SG90 ×4 on GPIO4–7, LEDC ch 0–3, ESP32-S3 low-speed mode)
- 上級雲台已在 PINMAP 取消；`gimbalServoDriver` 的移除是 S2，本次（S1）沒動
- Topology proposal: `Components/Servo/INTEGRATION.md`
- Per-model cores (Sg90Core) via DeepSeek spec, not hand-written in this commit
