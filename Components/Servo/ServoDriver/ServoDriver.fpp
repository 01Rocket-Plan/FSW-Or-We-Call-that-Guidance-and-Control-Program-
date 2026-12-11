@ SG90/MG90S PWM driver (TAIL on DsMcu / GIMBAL instance on UsMcu). Identity via params model+role.
module Components {

  @ Tail (DS, default MG90S) / gimbal (US instance, default SG90) PWM driver. Base ID 0x3000; gimbal instance 0x3200.
  @ Connect to rg1kHz; internal ZOH at pwm_hz (default MG90S_PWM_HZ = SG90_PWM_HZ = 50). Clamp to pulse_min/max.
  @ 下傳政策（#38，Edward 2026-11-10）：指令照 1 kHz 收；事件只在狀態「剛改變」那一拍記
  @ （LockNeutral、PulseClamped、CmdDropped、UvSeen），遙測在改變那一拍寫一次，其餘 1 Hz。
  @ No sleep; time only from F´ time service. Valid (model,role,channel_count):
  @   (SG90, TAIL, 4), (MG90S, TAIL, 4), (SG90, GIMBAL, 2), (MG90S, GIMBAL, 2)
  @   — else SELFTEST → FAULT + ModelRoleMismatch (reason 3).
  passive component ServoDriver {

    sync input port schedIn: Svc.Sched
    time get port timeCaller

    @ actuatorMgr → this driver
    sync input port cmdIn: RocketTypes.ServoCmdPort
    @ Undervoltage: event only, no motion change
    sync input port uvIn: RocketTypes.UvStatePort

    @ Actual output µs (Sim topology may connect; flight may leave open)
    output port pwmOut: RocketTypes.ServoCmdPort

    command recv port cmdDispIn
    command reg port cmdRegOut
    command resp port cmdResponseOut
    telemetry port tlmOut
    event port eventOut
    text event port textEventOut
    param get port prmGetOut
    param set port prmSetOut

    telemetry drvState: RocketTypes.DrvState
    telemetry lastSeq: U32
    telemetry lastPulse0_us: U16
    telemetry lastPulse1_us: U16
    telemetry lastPulse2_us: U16
    telemetry lastPulse3_us: U16
    telemetry cmdAge_s: F32
    telemetry uvState: RocketTypes.UvState
    @ 目前是否鎖中位（ActuatorMgr 每拍送 lockNeutral；這裡只在改變時立刻更新）
    telemetry lockNeutral: bool
    telemetry clampCount: U32
    telemetry dropCount: U32
    @ Formal identity (mirrors params; written every tlm cycle and on READY)
    telemetry model: ServoModel
    telemetry role: ServoRole

    event EnterReady() severity activity high format "ServoDriver READY"
    event EnterFault(reason: U8) severity warning high format "ServoDriver FAULT reason={}"
    event CmdDropped(seq: U32, reason: U8) severity warning low format "ServoCmd drop seq={} reason={}"
    event PulseClamped(ch: U8, raw: U16, used: U16) severity warning low format "ch{} clamp {}→{}"
    event CmdTimeout(age_s: F32) severity warning high format "ServoCmd timeout age_s={}"
    event LockNeutral(source: U8) severity activity high format "lockNeutral source={}"
    event UvSeen(st: RocketTypes.UvState) severity activity high format "UvState={}"
    @ SELFTEST rejected (model,role,channel_count); EnterFault(reason=3) also fired
    event ModelRoleMismatch(model: ServoModel, role: ServoRole, channel_count: U8) \
      severity warning high \
      format "ServoDriver model/role mismatch model={} role={} ch={}"

    @ Hardware model — SG90 or MG90S (metal gear). Default MG90S = DS tail.
    @ Gimbal instance (US, role=GIMBAL) topology must override model=SG90 (unless gimbal is MG90S).
    param model: ServoModel default ServoModel.MG90S
    @ Role — TAIL (DS, 4 ch) or GIMBAL (US, 2 ch)
    param role: ServoRole default ServoRole.TAIL
    param neutral_us: U16 default MG90S_NEUTRAL_US
    param pulse_min_us: U16 default MG90S_PULSE_MIN_US
    param pulse_max_us: U16 default MG90S_PULSE_MAX_US
    param cmd_timeout_s: F32 default 0.05
    param pwm_hz: U16 default MG90S_PWM_HZ
    param channel_count: U8 default 4
    param selftest_deadline_s: F32 default 1.0
  }

}
