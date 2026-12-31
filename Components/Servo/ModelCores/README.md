# Servo Model Cores

Pure C++14 host-testable cores + simulators for SG90 and MG92B actuators.
No F´, no ESP-IDF, no sleeps, no wall-clock, no dynamic allocation in
steady state. Constants match `ServoTypes` (FPP identity).

## Contents

| File | Responsibility |
|---|---|
| `Sg90Core.{hpp,cpp}`       | SG90 pulse clamp / map (1000–2000 µs, 50 Hz, **180° 定位型**) |
| `Mg92bCore.{hpp,cpp}`     | MG92B pulse clamp / map (1000–2000 µs, 50 Hz, **180° 定位型**) + lock/fire accessors |
| `Sg90SimDevice.{hpp,cpp}`  | 4-channel SG90 slew simulator |
| `Mg92bSimDevice.{hpp,cpp}`| 4-slot MG92B slew simulator (SEP uses 2: SEP_L, SEP_R) |

## 行程（2026-11-11 定案）

Edward 冷測確認手上的「360°」SG90／MG996R 是**連續旋轉版**（脈寬控轉速、不能定位）→ 不能用。
改用 **SG90 180°（定位型，TowerPro 標準版）** 與 **MG996R 180°（定位型）**：`kTravelDeg = 180`，1000–2000 µs ↔ −90°…+90°。
`ActuatorMgr.usPerRad` = 1000 µs / π rad = **318.31 µs/rad**（尾翼 ±30° = ±167 µs）。
買的時候認「180°」，**不要**買標「360°」「連續旋轉」「continuous」的。

## Conventions

- Pulse units: microseconds (`uint16_t`).
- Angle units: degrees (`float`), `0° == neutral` (1500 µs).
- Angle maps linearly: pulse span `[min,max]` ⇔ `[-kTravelDeg/2, +kTravelDeg/2]`.
- Time advances **only** via `tick(dt_s)` — no `sleep`, no `std::chrono`.

## Slew assumptions (datasheet-nominal, NOT vehicle-measured)

| Model   | Datasheet spec    | `kSlewDegPerSec` |
|---------|-------------------|------------------|
| SG90    | ~0.10 s / 60°     | **600**          |
| MG92B   | 0.13 s / 60° @ 5.0 V（TowerPro 產品頁；6.0 V 為 0.08 s / 60°） | **461.5** |

These are nominal datasheet figures at moderate load and are explicitly
labelled as assumptions so SIL telemetry is causally reasonable — not a
measurement of any specific unit. Any vehicle-specific performance number
must not be baked in here.

## Non-goals

- LEDC/timer PWM backends (see `Components/Servo/Pwm`).
- NvFlags / fire-once policy (see `SepServoDriver` / `SepSimCore`).
- Topology wiring (see `INTEGRATION.md`).


## Integration (this tree)

- Registered as F´ module `Components_Servo_ModelCores` via `Components/CMakeLists.txt`.
- `ServoDriver` / `SepServoDriver` call `Sg90Core` / `Mg92bCore` for model hard-limit clamp (then optional tighter param window). Board pins stay in `Pwm/ServoPwmPins.hpp`.
- `ServoDriverSim` / `SepServoDriverSim` feed commanded µs into `Sg90SimDevice` / `Mg92bSimDevice` and `tick(0.02)` each PWM period so SIL can observe shaft angle (telemetry names deferred).
- Host: `CXX="python3 -m ziglang c++" bash Components/Servo/run_sim_host_tests.sh`

## Build integration (suggested)

CMake target `Components_Servo_ModelCores`:

```cmake
add_library(Components_Servo_ModelCores STATIC
  Sg90Core.cpp
  Mg92bCore.cpp
  Sg90SimDevice.cpp
  Mg92bSimDevice.cpp
)
target_include_directories(Components_Servo_ModelCores PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../../..)
target_compile_features(Components_Servo_ModelCores PUBLIC cxx_std_14)
target_compile_options(Components_Servo_ModelCores PRIVATE -Wall -Wextra -Werror)
```

`MOD_DEPS` for the drivers/Sims (`ServoDriver`, `SepServoDriver` and their
Sim shells) should list `Components_Servo_ModelCores`.

Host test target (not in F´ build):

```cmake
add_executable(ModelCoresHostTests test/ut/ModelCoresTest.cpp)
target_link_libraries(ModelCoresHostTests PRIVATE Components_Servo_ModelCores)
target_compile_options(ModelCoresHostTests PRIVATE -std=c++14 -Wall -Wextra -Werror)
```

## Acceptance

`test/ut/ModelCoresTest.cpp` exercises:

1. Clamp (900→1000, 2100→2000, mid unchanged, flag correct) — both cores.
2. Pulse/angle round-trip at neutral, min, max; saturation outside travel.
3. SG90 slew: 30° after 0.05 s (±2°); reaches +90° end-stop and holds.
4. MG92B slew: ~23.08° after 0.05 s (±2°); reaches +90° end-stop and holds.
5. MG92B separation defaults: `lockPulseUs()` = 1500, `firePulseUs()` = 1542, difference ≈ 7.5° (PINMAP 5～10°).
5. `dt = 0` (and negative) is a no-op.
6. Channels are independent.
7. Out-of-range channel index is ignored.
8. Static review: implementation contains no `sleep`, no `std::chrono`,
   no `<thread>`, no dynamic allocation.

## MG92B（S1，PINMAP v1.0）

分離舵機由 3×MG996R 改為 **2×MG92B**（左右各一）。`Mg996rCore`／`Mg996rSimDevice` 已移除。

| 項目 | 數值 | 出處 |
|---|---|---|
| 速度 | 0.13 s/60°（5.0 V）、0.08 s/60°（6.0 V） | TowerPro MG92B 產品頁 <https://towerpro.com.tw/product/mg92b/> |
| 扭力 | 3.1 kg·cm（5.0 V）、3.5 kg·cm（6.0 V） | 同上 |
| 工作電壓 | 5.0～6.6 V | 同上 |
| 死區 | 1 µs | 同上 |
| 脈寬範圍、行程 | TowerPro 頁面**沒有寫**。沿用 1000–2000 µs、中位 1500 µs、180°（Adafruit 的 MG92B 商品頁寫約 180°、1.5 ms 中位、約 1／2 ms 兩端：<https://www.adafruit.com/product/2307>） | **TODO verify on bench** |
| 分離預設 | `lock_us` 1500、`fire_us` 1542（往外 7.5°，PINMAP 5～10° 的中間值） | 鎖定／釋放脈寬與方向 TBD（PINMAP §8 第 5 項），**TODO verify on bench** |

MG92B 也有標「360°」的連續旋轉版；分離要用定位型。
