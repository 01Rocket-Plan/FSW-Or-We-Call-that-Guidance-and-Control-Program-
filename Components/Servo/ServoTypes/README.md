# ServoTypes

Formal FPP identity for servo driver instances:

- `ServoModel` — `SG90` = 0、`MG996R` = 1、`MG92B` = 2。`MG996R` 已沒有任何驅動使用，只為了讓遙測的數值不變而保留；設定成 `MG996R` 會 FAULT
- `ServoRole` — `TAIL` = 0 / `GIMBAL` = 1 / `SEP` = 2 / `CHUTE` = 3。`GIMBAL` 只保留數值，讓遙測編號不變（同 S1 保留 `MG996R` 的做法）；上級雲台已取消，沒有驅動接受它。`CHUTE` 是上級開傘（S2）
- Channel enums — `TailChannel`, `SepChannel`（`SEP_L`, `SEP_R`：分離左右各一）, `ChuteChannel`（`CHUTE_US`）。`GimbalChannel` 已移除
- 允許的組合：`(SG90, TAIL, 4)`（ServoDriver）、`(MG92B, SEP, 2)`（SepServoDriver）、`(SG90, CHUTE)`（ChuteServoDriver）
- 上級開傘脈寬常數：`SG90_CHUTE_CLOSED_US` = 1500、`SG90_CHUTE_OPEN_US` = 2000（中位 +90°；開／關角度與方向 TBD，PINMAP §8 第 5 項）
- Per-model pulse / PWM constants (`SG90_*`, `MG92B_*`)，另有分離預設 `MG92B_SEP_LOCK_US` = 1500、`MG92B_SEP_FIRE_US` = 1542

Drivers take `model` / `role` params and FAULT on mismatch in SELFTEST.
Board pins stay in `Components/Servo/Pwm/ServoPwmPins.hpp`.
Topology wiring proposal: `Components/Servo/INTEGRATION.md`.
