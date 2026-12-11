# ServoTypes

Formal FPP identity for servo driver instances:

- `ServoModel` — `SG90` / `MG996R` / `MG90S`（MG90S=2，接在最後）
- `ServoRole` — `TAIL` / `GIMBAL` / `SEP`
- Channel enums — `TailChannel`, `GimbalChannel`, `SepChannel`
- Per-model pulse / PWM constants (`SG90_*`, `MG90S_*`, `MG996R_*`)
- Allowed: `(SG90|MG90S, TAIL, 4)`, `(SG90|MG90S, GIMBAL, 2)`, `(MG996R, SEP)`

Drivers take `model` / `role` params and FAULT on mismatch in SELFTEST.
Board pins stay in `Components/Servo/Pwm/ServoPwmPins.hpp`.
Topology wiring proposal: `Components/Servo/INTEGRATION.md`.
