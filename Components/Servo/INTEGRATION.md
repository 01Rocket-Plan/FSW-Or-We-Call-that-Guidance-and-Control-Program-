# Servo topology integration (proposal — Deployments/ not edited yet)

> Author: Evgeny (servo group) | 2026-11-03 Asia/Taipei；2026-12-30 S1 依 `docs/hardware/PINMAP.md`（v1.0）更新分離與尾翼腳位
> Status: **proposal for chief engineer**. Do **not** merge topology changes until approved.
> Formal identity: `Components/Servo/ServoTypes/ServoTypes.fpp` (`ServoModel` / `ServoRole`).

Board pins remain in `Components/Servo/Pwm/ServoPwmPins.hpp`, now following `docs/hardware/PINMAP.md` (ESP32-S3). LEDC on ESP32-S3 has only **low-speed** mode; `PwmOut` uses `LEDC_LOW_SPEED_MODE`.

## Instance table

| Instance | Component | Board | Base ID | Rate group | `model` | `role` | `channel_count` |
|---|---|---|---|---|---|---|---|
| `servoDriver` | `Components.ServoDriver` | DsMcu | `0x3000` | rg1kHz | `SG90` | `TAIL` | `4` |
| `sepServoDriver` | `Components.SepServoDriver` | DsMcu | `0x3100` | rg1kHz | `MG92B` | `SEP` | (fixed 2: SEP_L, SEP_R) |
| `gimbalServoDriver` | `Components.ServoDriver` | UsMcu | `0x3200` | rg1kHz | `SG90` | `GIMBAL` | `2` |
| `servoDriverSim` | `Components.ServoDriverSim` | DsMcu Sim | `0x3080` | rg1kHz | `SG90` | `TAIL` | `4` |
| `sepServoDriverSim` | `Components.SepServoDriverSim` | DsMcu Sim | `0x3180` | rg1kHz | `MG92B` | `SEP` | (fixed 2: SEP_L, SEP_R) |
| `gimbalServoDriverSim` | `Components.ServoDriverSim` | UsMcu Sim | `0x3280` | rg1kHz | `SG90` | `GIMBAL` | `2` |

Sim base IDs = real + `0x80` (conventions).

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

### UsMcu — `gimbalServoDriver` (GIMBAL)

Same pattern as tail `servoDriver`, but:

- Base ID `0x3200`, params `role=GIMBAL`, `channel_count=2`
- GPIO `{25,26}` (PITCH/ROLL), LEDC ch `{0,1}`, timer `0` — 上級雲台已在 PINMAP 取消；移除 `gimbalServoDriver` 是 S2，S1 不動
- `actuatorMgr` (US) → `cmdIn` with `pulse_us[0]`=PITCH, `[1]`=ROLL; `[2]`/`[3]` ignored by driver

## Connections (Sim)

Mirror the real wiring. Prefer Sim instances in SIL topologies:

- `pwmOut` **must** be connected to a recorder / SIL harness so commanded µs (and later SimDevice angles) are visible.
- `sepReleasedGet` / `sepReleasedSet` → `nvFlags` Sim or a test double implementing `Power.SepReleased*`.

## Param defaults vs topology overrides

FPP defaults already match the primary instance (`ServoDriver` → SG90/TAIL/4; `SepServoDriver` → MG92B/SEP). Topology **must** override for gimbal:

```
gimbalServoDriver.role = GIMBAL
gimbalServoDriver.channel_count = 2
```

SELFTEST FAULTs with `ModelRoleMismatch` + `EnterFault(reason=3)` if `(model,role,channel_count)` is not an allowed combo.

## Out of scope here

- Editing any file under `Deployments/` (pending chief approval).
- `Sg90Core` / `Mg92bCore` / SimDevices — requirements for DeepSeek: `/workspace/servo/deepseek_req_servo_cores_v1.md`.
