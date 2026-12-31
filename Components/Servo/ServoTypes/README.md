# ServoTypes

Formal FPP identity for servo driver instances:

- `ServoModel` — `SG90` = 0、`MG996R` = 1、`MG92B` = 2。`MG996R` 已沒有任何驅動使用，只為了讓遙測的數值不變而保留；設定成 `MG996R` 會 FAULT
- `ServoRole` — `TAIL` / `GIMBAL` / `SEP`
- Channel enums — `TailChannel`, `GimbalChannel`, `SepChannel`（`SEP_L`, `SEP_R`：分離左右各一）
- 允許的組合：`(SG90, TAIL, 4)`、`(SG90, GIMBAL, 2)`、`(MG92B, SEP, 2)`
- Per-model pulse / PWM constants (`SG90_*`, `MG92B_*`)，另有分離預設 `MG92B_SEP_LOCK_US` = 1500、`MG92B_SEP_FIRE_US` = 1542

Drivers take `model` / `role` params and FAULT on mismatch in SELFTEST.
Board pins stay in `Components/Servo/Pwm/ServoPwmPins.hpp`.
Topology wiring proposal: `Components/Servo/INTEGRATION.md`.
