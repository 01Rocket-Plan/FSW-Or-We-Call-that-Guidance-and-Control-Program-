# ServoDriver

- Owner: servo group (Evgeny)
- Formal identity: params `model`/`role` from `Components/Servo/ServoTypes` — allowed `(SG90,TAIL,4)` only; else SELFTEST FAULT + `ModelRoleMismatch`
- Instance: DS tail `servoDriver` 0x3000
- PWM: `Components/Servo/Pwm` (pins in `ServoPwmPins.hpp`, per `docs/hardware/PINMAP.md`: tail SG90 ×4 on GPIO4–7, LEDC ch 0–3, ESP32-S3 low-speed mode)
- S2：上級雲台已在 PINMAP 取消，`ServoDriver` 不再接受 `(SG90, GIMBAL, 2)`；Base ID 0x3200 改給上級開傘 `ChuteServoDriver`
- Topology proposal: `Components/Servo/INTEGRATION.md`
- Per-model cores (Sg90Core) via DeepSeek spec, not hand-written in this commit
