@ US parachute SG90 driver (UsMcu GPIO4, LEDC ch 0, timer 0, 50 Hz; PINMAP §1, §1.1, §4). Identity via params model+role.
module Components {

  @ SG90 CHUTE (UsMcu). Base ID 0x3200. Valid (model,role)=(SG90,CHUTE) else FAULT.
  @ Handshake OFF→INIT→SELFTEST→READY/FAULT. Deploys once, then holds open_us.
  @ Trigger timer lives in FlightMode (FM-18); this driver only reacts to ChuteCmd.
  passive component ChuteServoDriver {

    sync input port schedIn: Svc.Sched
    time get port timeCaller

    @ FlightMode chuteCmdOut（FM-IN-7）：FlightMode 的上級開傘計時到了才送，stage = US
    sync input port cmdIn: RocketTypes.ChuteCmdPort
    sync input port uvIn: RocketTypes.UvStatePort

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
    telemetry deployed: bool
    telemetry pulse_us: U16
    telemetry uvState: RocketTypes.UvState
    telemetry model: ServoModel
    telemetry role: ServoRole
    telemetry dropCount: U32

    event EnterReady() severity activity high format "ChuteServoDriver READY"
    event EnterFault(reason: U8) severity warning high format "ChuteServo FAULT reason={}"
    @ 同原因連續丟棄只記第一筆
    event CmdDropped(seq: U32, reason: U8) severity warning low format "ChuteCmd drop seq={} reason={}"
    event ChuteDeployed(open_us: U16) severity activity high format "US chute deployed, pulse={} us"
    @ 已開傘後又收到命令：只記第一筆，舵機不動
    event ChuteAlreadyDeployed() severity warning low format "US chute already deployed (once-only)"
    event UvSeen(st: RocketTypes.UvState) severity activity high format "UvState={}"
    @ SELFTEST rejected (model,role); EnterFault(reason=3) also fired
    event ModelRoleMismatch(model: ServoModel, role: ServoRole) \
      severity warning high \
      format "ChuteServoDriver model/role mismatch model={} role={}"

    @ Hardware model — must be SG90
    param model: ServoModel default ServoModel.SG90
    @ Role — must be CHUTE
    param role: ServoRole default ServoRole.CHUTE
    @ 關閉位置（預設中位 1500 µs）。開／關角度與方向 TBD（PINMAP §8 第 5 項）
    param closed_us: U16 default SG90_CHUTE_CLOSED_US
    @ 開啟位置（預設 2000 µs = 中位 +90°，PINMAP「轉 90°」）。方向相反時設 1000。TODO verify on bench
    param open_us: U16 default SG90_CHUTE_OPEN_US
    param pulse_min_us: U16 default SG90_PULSE_MIN_US
    param pulse_max_us: U16 default SG90_CHUTE_OPEN_US
    param selftest_deadline_s: F32 default 1.0
  }

}
