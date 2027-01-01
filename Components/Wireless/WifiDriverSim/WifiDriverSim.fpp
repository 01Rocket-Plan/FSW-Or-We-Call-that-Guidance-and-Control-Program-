module Components {

  @ WiFi 傳輸 Sim；Base ID 0x8980（＝0x8900+0x80）
  @ 埠集合與 WifiDriver／BleDriver 相同，可替換拓樸實例（LINK_PHY=WIFI）；不宣告硬體型號／角色。
  @ 不得讀取任何 truth／飛行狀態；關聯／斷線／送出槽由 prm 注入（WifiHalSim）。
  passive component WifiDriverSim {

    sync input port dataIn: Svc.ComDataWithContext
    output port dataOut: Svc.ComDataWithContext
    output port comStatusOut: Fw.SuccessCondition
    output port healthOut: RfHealth

    sync input port run: Svc.Sched

    time get port timeCaller
    param get port prmGetOut
    param set port prmSetOut
    telemetry port tlmOut
    event port logOut
    text event port logTextOut
    command recv port cmdIn
    command reg port cmdRegOut
    command resp port cmdResponseOut

    param txTimeout_s: F64 default 1.0
    param initDeadline_s: F64 default 2.0
    param selftestDeadline_s: F64 default 2.0
    param readyDeadline_s: F64 default 5.0
    param txTimeoutLimit: U32 default 3

    @ 模擬：HAL／堆疊每拍最多收幾個資料報（滿了 send 失敗、下一拍續送）
    param simTxSlotsPerTick: U32 default 8
    @ 模擬：連上後每 N 拍自動斷一次（0＝不斷）
    param simLinkDropEveryTicks: U32 default 0
    @ 模擬：斷線後 N 拍自動重連（0＝不自動重連）
    param simReconnectAfterTicks: U32 default 0

    @ ---- STA 固定靜態 IP（格式 (a<<24)|(b<<16)|(c<<8)|d）、UDP 埠與重連退避（加在最後以維持既有參數 ID）----
    param localPort: U16 default 4211
    param peerIp: U32 default 0xC0A80401
    param peerPort: U16 default 4211
    param staticIp: U32 default 0xC0A8040B
    param subnetMask: U32 default 0xFFFFFF00
    param gatewayIp: U32 default 0xC0A80401
    param reconnectInitMs: U32 default 500
    param reconnectMaxMs: U32 default 5000
    param faultRetry_s: F64 default 5.0

    telemetry State: RocketTypes.DrvState
    telemetry TxDroppedCount: U32
    telemetry SentFrames: U32
    telemetry LinkUp: bool
    telemetry LinkDownCount: U32
    telemetry ReconnectCount: U32

    event RfState(fromState: RocketTypes.DrvState, toState: RocketTypes.DrvState)       severity activity high format "WifiDriverSim {} -> {}"
    event RfFault(code: U32) severity warning high format "WifiDriverSim FAULT code={}"
    event WifiLinkUp() severity activity low format "WifiDriverSim link up" throttle 20
    event WifiLinkDown(downCount: U32) severity warning low format "WifiDriverSim link down count={}" throttle 20
    event WifiRestart(count: U32) severity activity high format "WifiDriverSim re-INIT after FAULT count={}" throttle 20
  }

}
