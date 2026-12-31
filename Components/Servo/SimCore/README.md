# Servo SimCore

Framework-free cores for `ServoDriverSim` / `SepServoDriverSim` (host-tested).

- `ServoSimCore`: tail 4 ch; validates `(SG90,TAIL,4)` only. The US gimbal is cancelled (PINMAP §1, S2): `(SG90,GIMBAL,*)` now goes to FAULT
- `SepSimCore`: SEP_L／SEP_R（2×MG92B）fire-once，mask 0x03（bit0 = SEP_L，bit1 = SEP_R），兩顆同一拍釋放；預設 `lock_us` 1500、`fire_us` 1542；validates `(MG92B,SEP)`
- Tests: `CXX="python3 -m ziglang c++" Components/Servo/run_sim_host_tests.sh`
- Device-level slew sims: `Components/Servo/ModelCores/` (Sg90SimDevice / Mg92bSimDevice; see that README)
