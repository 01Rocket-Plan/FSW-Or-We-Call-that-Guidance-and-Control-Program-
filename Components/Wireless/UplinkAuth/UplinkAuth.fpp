module Components {

  @ 上行解幀＋HMAC-SHA256＋防重放＋白名單＋冪等中止＋ACK（type=0x05）回傳
  @ Base ID 0x8300（docs/conventions.md §5）
  @ linkDriver.dataOut → dataIn；通過驗證的指令回送 ACK LogicalPacket → ackOut（comQueue.comIn[1]）。
  @ 金鑰僅透過 IAuthNvStore（外部設定／NVS）載入，禁止入庫真金鑰。
  passive component UplinkAuth {

    @ 來自 linkDriver.dataOut 的原始空中幀（載體中性，WiFi／BLE 通用）
    guarded input port dataIn: Svc.ComDataWithContext

    @ 來自 flightMode.modeOut 的即時飛行模式（白名單模式檢查用）
    guarded input port modeIn: RocketTypes.ModePort

    @ 驗證通過後輸出 ACK LogicalPacket（type=0x05）→ comQueue.comIn[1]
    output port ackOut: Svc.ComDataWithContext

    time get port timeCaller
    param get port prmGetOut
    param set port prmSetOut
    telemetry port tlmOut
    event port logOut
    text event port logTextOut
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut

    @ 本機載具識別碼（1=DS, 2=US；對應 FrameSource::DS/US）
    param vehicleId: U8 default 1

    @ 下行 ACK 暫定 APID（11-bit；待首席對照遙測字典確認）
    param ackApid: U16 default 5

    telemetry AcceptedCount: U32
    telemetry RejectedCount: U32
    telemetry ReplayCount: U32
    telemetry AuthFailCount: U32
    telemetry DeframeErrorCount: U32
    telemetry AckSentCount: U32
    telemetry AbortLatched: bool
    telemetry LastCmdCounter: U32

    event AbortAccepted(cmdCounter: U32, alreadyLatched: bool) \
      severity warning high \
      format "UplinkAuth ABORT accepted cmdCounter={} alreadyLatched={}"

    event CmdAccepted(cmdCounter: U32, cmdOpcode: U16) \
      severity activity high \
      format "UplinkAuth CMD accepted cmdCounter={} opcode=0x{x}"

    event CmdRejected(reason: U8, cmdOpcode: U16, cmdCounter: U32) \
      severity warning low \
      format "UplinkAuth CMD rejected reason={} opcode=0x{x} cmdCounter={}" \
      throttle 20

    event DeframeError(status: U8, len: U32) \
      severity warning low \
      format "UplinkAuth deframe error status={} len={}" \
      throttle 20

    event MissingPsk() \
      severity warning high \
      format "UplinkAuth PSK not loaded (fail-closed; signed commands will be rejected)"
  }

}
