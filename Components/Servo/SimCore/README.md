# Servo SimCore

Framework-free cores for `ServoDriverSim` / `SepServoDriverSim` (host-tested).

- `ServoSimCore`: tail 4 ch / gimbal 2 ch; validates `(SG90,TAIL,4)`, `(MG90S,TAIL,4)`, `(SG90,GIMBAL,2)` or `(MG90S,GIMBAL,2)`
- `SepSimCore`: SEP_1..3 fire-once (mask 0x07); validates `(MG996R,SEP)`
- Tests: `CXX="python3 -m ziglang c++" Components/Servo/run_sim_host_tests.sh`
- Device-level slew sims: `Components/Servo/ModelCores/` (Sg90SimDevice / Mg90sSimDevice / Mg996rSimDevice; see that README)
