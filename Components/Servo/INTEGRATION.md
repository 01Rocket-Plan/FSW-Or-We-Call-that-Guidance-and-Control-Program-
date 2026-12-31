# Servo topology integration (proposal — Deployments/ not edited yet)

> Author: Evgeny (servo group) | 2026-11-03 Asia/Taipei；2026-12-30 S1 依 `docs/hardware/PINMAP.md`（v1.0）更新分離與尾翼腳位；S2 移除上級雲台、新增上級開傘 SG90
> Status: S1／S2 已由伺服組在 `Deployments/UsMcu` 接上 Sim 版開傘驅動；真機驅動的接線見下方。
> Formal identity: `Components/Servo/ServoTypes/ServoTypes.fpp` (`ServoModel` / `ServoRole`).

Board pins remain in `Components/Servo/Pwm/ServoPwmPins.hpp`, now following `docs/hardware/PINMAP.md` (ESP32-S3). LEDC on ESP32-S3 has only **low-speed** mode; `PwmOut` uses `LEDC_LOW_SPEED_MODE`.

## Instance table

| Instance | Component | Board | Base ID | Rate group | `model` | `role` | `channel_count` |
|---|---|---|---|---|---|---|---|
| `servoDriver` | `Components.ServoDriver` | DsMcu | `0x3000` | rg1kHz | `SG90` | `TAIL` | `4` |
| `sepServoDriver` | `Components.SepServoDriver` | DsMcu | `0x3100` | rg1kHz | `MG92B` | `SEP` | (fixed 2: SEP_L, SEP_R) |
| `chuteServoDriver` | `Components.ChuteServoDriver` | UsMcu | `0x3200` | rg1kHz | `SG90` | `CHUTE` | (fixed 1: CHUTE_US) |
| `servoDriverSim` | `Components.ServoDriverSim` | DsMcu Sim | `0x3080` | rg1kHz | `SG90` | `TAIL` | `4` |
| `sepServoDriverSim` | `Components.SepServoDriverSim` | DsMcu Sim | `0x3180` | rg1kHz | `MG92B` | `SEP` | (fixed 2: SEP_L, SEP_R) |
| `chuteServoDriverSim` | `Components.ChuteServoDriverSim` | UsMcu Sim | `0x3280` | rg1kHz | `SG90` | `CHUTE` | (fixed 1: CHUTE_US) |

Sim base IDs = real + `0x80` (conventions). Base ID `0x3200` was the cancelled US gimbal instance; S2 reuses it for the US parachute.

## Connections (real drivers)

### DsMcu — `servoDriver` (TAIL)

| From | Port | To | Port |
|---|---|---|---|
| rate group rg1kHz | `RateGroupMemberOut[n]` | `servoDriver` | `schedIn` |
| `actuatorMgr` | servo cmd out (tail) | `servoDriver` | `cmdIn` |
| `powerMonitor` / UV source | `UvState` out | `servoDriver` | `uvIn` |
| (optional SIL) | — | `servoDriver` | `pwmOut` → Sim observer |
| F´ services | time / cmd / tlm / event / param | `servoDriver` | `timeCaller`, `cmdDispIn`, `cmdRegOut`, `cmdResponseOut`, `tlmOut`, `eventOut`, `textEventOut`, `prmGetOut`, `prmSetOut` |

`configure(...)` at topology init: TAIL GPIO `{4,5,6,7}`, LEDC ch `{0,1,2,3}`, timer `0` (PINMAP §3) (`ServoPwmPins::TAIL_*`).

### DsMcu — `sepServoDriver` (SEP)

| From | Port | To | Port |
|---|---|---|---|
| rg1kHz | member | `sepServoDriver` | `schedIn` |
| `actuatorMgr` | sep cmd out | `sepServoDriver` | `cmdIn` |
| UV source | `UvState` | `sepServoDriver` | `uvIn` |
| `sepServoDriver` | `sepReleasedGet` | `nvFlags` | `sepReleasedGet` (`Power.SepReleasedGet`) |
| `sepServoDriver` | `sepReleasedSet` | `nvFlags` | `sepReleasedSet` (`Power.SepReleasedSet`) |
| F´ services | (same set as above) | `sepServoDriver` | (same) |

`configure(...)`: SEP GPIO `{15,16}`（SEP_L, SEP_R）, LEDC ch `{4,5}`, timer `0`（2×MG92B 左右各一，PINMAP §1、§3；取代 3×MG996R）.

Separation mask: bit0 = SEP_L, bit1 = SEP_R, valid bits `0x03`. Both release on the same tick (no stagger; `ActuatorMgr` parameter `sepStagger_s` removed). FlightMode still emits `sepMask = 0x07` (FlightMode unchanged); `ActuatorMgr` and `SepServoDriver` mask it to `0x03`. Defaults `lock_us = 1500`, `fire_us = 1542` (long arm outward ≈7.5°, middle of PINMAP 5～10°); lock/release pulse and direction are TBD (PINMAP §8 item 5), TODO verify on bench.

### UsMcu — `chuteServoDriver` (CHUTE)

| From | Port | To | Port |
|---|---|---|---|
| rg1kHz | member | `chuteServoDriver` | `schedIn` |
| `flightMode` | `chuteCmdOut` (`RocketTypes.ChuteCmdPort`) | `chuteServoDriver` | `cmdIn` |
| UV source | `UvState` | `chuteServoDriver` | `uvIn` |
| F´ services | (same set as above) | `chuteServoDriver` | (same) |

- Base ID `0x3200`（原雲台實例位置），params `model=SG90`, `role=CHUTE`
- `configure(...)`: CHUTE GPIO `4`, LEDC ch `0`, timer `0`, 50 Hz（PINMAP §4；`ServoPwmPins::CHUTE_*`）
- 觸發：上級開傘計時器在 FlightMode（FM-18，`t_chute_us_s` 預設 1.5 s，從上級分離開關斷開、進入 `US_COAST` 開始算）。計時到了 FlightMode 從 `chuteCmdOut` 送 `ChuteCmd(stage=US, valid=true)`。驅動不自己計時，FlightMode 不改。
- 只在 READY 後接受；接受後開到 `open_us` 並保持。之後的命令不再動舵機（`ChuteAlreadyDeployed` 只記一次）。`stage` 不是 US 的命令丟棄。
- 預設 `closed_us=1500`、`open_us=2000`（中位 +90°）。開／關角度與方向是 TBD（PINMAP §8 第 5 項）；方向相反時把 `open_us` 設成 1000。
- 只開一次只在這次開機內有效：NvFlags 沒有上級傘閂鎖。
- SIL：`Deployments/UsMcu` 已接 `chuteServoDriverSim`（rg1kHz member 1，`flightMode.chuteCmdOut → chuteServoDriverSim.cmdIn`）。真機部署換成 `chuteServoDriver` 0x3200，並呼叫 `configure`。

## Connections (Sim)

Mirror the real wiring. Prefer Sim instances in SIL topologies:

- `pwmOut` **must** be connected to a recorder / SIL harness so commanded µs (and later SimDevice angles) are visible.
- `sepReleasedGet` / `sepReleasedSet` → `nvFlags` Sim or a test double implementing `Power.SepReleased*`.

## Param defaults vs topology overrides

FPP defaults already match the instances (`ServoDriver` → SG90/TAIL/4; `SepServoDriver` → MG92B/SEP; `ChuteServoDriver` → SG90/CHUTE). No topology override is needed.

SELFTEST FAULTs with `ModelRoleMismatch` + `EnterFault(reason=3)` if `(model,role,channel_count)` is not an allowed combo.

## Out of scope here

- `Sg90Core` / `Mg92bCore` / SimDevices — requirements for DeepSeek: `/workspace/servo/deepseek_req_servo_cores_v1.md`.
